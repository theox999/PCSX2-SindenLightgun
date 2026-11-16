#include "Camera.h"
#include <windows.h>
#include <dshow.h>
#include <dvdmedia.h>
#include <wrl/client.h>
#include <algorithm>
#include <atomic>
#include <cstring>
#include <memory>
#include <mutex>
#include <vector>

using Microsoft::WRL::ComPtr;

// Sample Grabber is a standard Windows filter; no private Sinden DLL is required.
MIDL_INTERFACE("0579154B-2B53-4994-B0D0-E773148EFF85") GrabberCallback : IUnknown
{
    virtual HRESULT STDMETHODCALLTYPE SampleCB(double, IMediaSample*) = 0;
    virtual HRESULT STDMETHODCALLTYPE BufferCB(double, BYTE*, LONG) = 0;
};
MIDL_INTERFACE("6B652FFF-11FE-4FCE-92AD-0266B5D7C78F") SampleGrabber : IUnknown
{
    virtual HRESULT STDMETHODCALLTYPE SetOneShot(BOOL) = 0;
    virtual HRESULT STDMETHODCALLTYPE SetMediaType(const AM_MEDIA_TYPE*) = 0;
    virtual HRESULT STDMETHODCALLTYPE GetConnectedMediaType(AM_MEDIA_TYPE*) = 0;
    virtual HRESULT STDMETHODCALLTYPE SetBufferSamples(BOOL) = 0;
    virtual HRESULT STDMETHODCALLTYPE GetCurrentBuffer(LONG*, LONG*) = 0;
    virtual HRESULT STDMETHODCALLTYPE GetCurrentSample(IMediaSample**) = 0;
    virtual HRESULT STDMETHODCALLTYPE SetCallback(GrabberCallback*, LONG) = 0;
};

namespace
{
    const CLSID GrabberClass = {0xc1f400a0, 0x3f08, 0x11d3, {0x9f, 0x0b, 0x00, 0x60, 0x08, 0x03, 0x9e, 0x37}};
    const CLSID NullRendererClass = {0xc1f400a4, 0x3f08, 0x11d3, {0x9f, 0x0b, 0x00, 0x60, 0x08, 0x03, 0x9e, 0x37}};
    struct Apartment
    {
        HRESULT status = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
        ~Apartment() { if (SUCCEEDED(status)) CoUninitialize(); }
        HRESULT Check() const { return status == RPC_E_CHANGED_MODE ? S_OK : status; }
    };

    void FreeMediaType(AM_MEDIA_TYPE& type)
    {
        if (type.cbFormat) CoTaskMemFree(type.pbFormat);
        if (type.pUnk) type.pUnk->Release();
        ZeroMemory(&type, sizeof(type));
    }

    BITMAPINFOHEADER* BitmapHeader(AM_MEDIA_TYPE& type, REFERENCE_TIME** interval = nullptr)
    {
        if (type.formattype == FORMAT_VideoInfo && type.cbFormat >= sizeof(VIDEOINFOHEADER))
        {
            auto* info = reinterpret_cast<VIDEOINFOHEADER*>(type.pbFormat);
            if (interval) *interval = &info->AvgTimePerFrame;
            return &info->bmiHeader;
        }
        if (type.formattype == FORMAT_VideoInfo2 && type.cbFormat >= sizeof(VIDEOINFOHEADER2))
        {
            auto* info = reinterpret_cast<VIDEOINFOHEADER2*>(type.pbFormat);
            if (interval) *interval = &info->AvgTimePerFrame;
            return &info->bmiHeader;
        }
        return nullptr;
    }

    struct Frames final : GrabberCallback
    {
        std::atomic<ULONG> references{1};
        std::atomic<bool> cancelled{false};
        HANDLE ready = CreateEventW(nullptr, TRUE, FALSE, nullptr);
        std::mutex mutex;
        std::vector<BYTE> pixels;
        int64_t timestamp = 0;
        int64_t receivedTicks = 0;
        HRESULT failure = S_OK;
        ~Frames() { if (ready) CloseHandle(ready); }
        HRESULT STDMETHODCALLTYPE QueryInterface(REFIID iid, void** object) override
        {
            if (!object) return E_POINTER;
            *object = nullptr;
            if (iid != __uuidof(IUnknown) && iid != __uuidof(GrabberCallback)) return E_NOINTERFACE;
            *object = static_cast<GrabberCallback*>(this);
            AddRef();
            return S_OK;
        }
        ULONG STDMETHODCALLTYPE AddRef() override { return ++references; }
        ULONG STDMETHODCALLTYPE Release() override
        {
            ULONG remaining = --references;
            if (!remaining) delete this;
            return remaining;
        }
        HRESULT STDMETHODCALLTYPE SampleCB(double, IMediaSample*) override { return E_NOTIMPL; }
        HRESULT STDMETHODCALLTYPE BufferCB(double time, BYTE* buffer, LONG length) override
        {
            if (cancelled.load()) return S_OK;
            LARGE_INTEGER arrived;
            QueryPerformanceCounter(&arrived);
            std::lock_guard<std::mutex> lock(mutex);
            if (!buffer || length < 0 || static_cast<size_t>(length) != pixels.size())
                failure = E_UNEXPECTED;
            else
            {
                std::memcpy(pixels.data(), buffer, pixels.size());
                timestamp = static_cast<int64_t>(time * 10000000.0);
                receivedTicks = arrived.QuadPart;
            }
            SetEvent(ready);
            return S_OK;
        }
    };

    struct Camera
    {
        Apartment apartment;
        ComPtr<IGraphBuilder> graph;
        ComPtr<ICaptureGraphBuilder2> builder;
        ComPtr<IBaseFilter> source;
        ComPtr<IBaseFilter> grabberFilter;
        ComPtr<SampleGrabber> grabber;
        ComPtr<IBaseFilter> sink;
        ComPtr<IMediaControl> control;
        ComPtr<IAMCameraControl> settings;
        ComPtr<Frames> frames;
        LONG oldExposure = 0, oldFlags = 0;
        bool restoreExposure = false;
        int width = 0, height = 0;
        bool bottomUp = true;
        DWORD thread = GetCurrentThreadId();
        ~Camera()
        {
            if (frames) { frames->cancelled.store(true); SetEvent(frames->ready); }
            if (control) control->Stop();
            if (restoreExposure && settings) settings->Set(CameraControl_Exposure, oldExposure, oldFlags);
            if (grabber) grabber->SetCallback(nullptr, 1);
        }
    };

    HRESULT BindCamera(const wchar_t* path, IBaseFilter** filter)
    {
        ComPtr<ICreateDevEnum> factory;
        HRESULT hr = CoCreateInstance(CLSID_SystemDeviceEnum, nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(&factory));
        if (FAILED(hr)) return hr;
        ComPtr<IEnumMoniker> devices;
        hr = factory->CreateClassEnumerator(CLSID_VideoInputDeviceCategory, &devices, 0);
        if (hr != S_OK) return HRESULT_FROM_WIN32(ERROR_NOT_FOUND);
        ComPtr<IMoniker> device;
        while (devices->Next(1, &device, nullptr) == S_OK)
        {
            ComPtr<IPropertyBag> properties;
            if (SUCCEEDED(device->BindToStorage(nullptr, nullptr, IID_PPV_ARGS(&properties))))
            {
                VARIANT value;
                VariantInit(&value);
                hr = properties->Read(L"DevicePath", &value, nullptr);
                bool matches = SUCCEEDED(hr) && value.vt == VT_BSTR && _wcsicmp(value.bstrVal, path) == 0;
                VariantClear(&value);
                if (matches) return device->BindToObject(nullptr, nullptr, IID_PPV_ARGS(filter));
            }
            device.Reset();
        }
        return HRESULT_FROM_WIN32(ERROR_NOT_FOUND);
    }

    HRESULT Configure(Camera& camera, double& fps)
    {
        ComPtr<IAMStreamConfig> stream;
        HRESULT hr = camera.builder->FindInterface(&PIN_CATEGORY_CAPTURE, &MEDIATYPE_Video,
            camera.source.Get(), IID_IAMStreamConfig, reinterpret_cast<void**>(stream.GetAddressOf()));
        if (FAILED(hr)) return hr;
        int count = 0, size = 0;
        hr = stream->GetNumberOfCapabilities(&count, &size);
        if (FAILED(hr)) return hr;
        if (size != sizeof(VIDEO_STREAM_CONFIG_CAPS) || count < 0 || count > 512) return E_UNEXPECTED;
        AM_MEDIA_TYPE* selected = nullptr;
        double best = -1e10;
        for (int index = 0; index < count; ++index)
        {
            AM_MEDIA_TYPE* type = nullptr;
            VIDEO_STREAM_CONFIG_CAPS caps = {};
            hr = stream->GetStreamCaps(index, &type, reinterpret_cast<BYTE*>(&caps));
            if (FAILED(hr)) continue;
            REFERENCE_TIME* interval = nullptr;
            BITMAPINFOHEADER* bitmap = BitmapHeader(*type, &interval);
            if (bitmap && interval && bitmap->biWidth > 0 && bitmap->biWidth <= 1280 &&
                std::abs(bitmap->biHeight) > 0 && std::abs(bitmap->biHeight) <= 720)
            {
                REFERENCE_TIME fastest = std::max<REFERENCE_TIME>(166667, caps.MinFrameInterval);
                if (caps.MaxFrameInterval > 0) fastest = std::min(fastest, caps.MaxFrameInterval);
                if (fastest > 0)
                {
                    double score = (bitmap->biWidth == 640 && std::abs(bitmap->biHeight) == 480 ? 10000.0 : 0.0);
                    score += 1000000000.0 / static_cast<double>(fastest);
                    score -= std::abs(static_cast<double>(bitmap->biWidth) * std::abs(bitmap->biHeight) - 307200.0) / 1000.0;
                    if (type->subtype == MEDIASUBTYPE_MJPG) score += 10;
                    if (score > best)
                    {
                        if (selected) { FreeMediaType(*selected); CoTaskMemFree(selected); }
                        selected = type;
                        type = nullptr;
                        best = score;
                        *interval = fastest;
                        fps = 10000000.0 / static_cast<double>(fastest);
                    }
                }
            }
            if (type) { FreeMediaType(*type); CoTaskMemFree(type); }
        }
        if (!selected) return VFW_E_INVALIDMEDIATYPE;
        hr = stream->SetFormat(selected);
        FreeMediaType(*selected);
        CoTaskMemFree(selected);
        return hr;
    }
}

int LB_CameraEnumerate(CameraInfo* items, int capacity, int* count)
{
    if (!count || capacity < 0 || (capacity > 0 && !items)) return E_INVALIDARG;
    *count = 0;
    Apartment apartment;
    if (FAILED(apartment.Check())) return apartment.Check();
    ComPtr<ICreateDevEnum> factory;
    HRESULT hr = CoCreateInstance(CLSID_SystemDeviceEnum, nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(&factory));
    if (FAILED(hr)) return hr;
    ComPtr<IEnumMoniker> devices;
    hr = factory->CreateClassEnumerator(CLSID_VideoInputDeviceCategory, &devices, 0);
    if (hr == S_FALSE) return S_OK;
    if (FAILED(hr)) return hr;
    ComPtr<IMoniker> device;
    HRESULT result = S_OK;
    while (devices->Next(1, &device, nullptr) == S_OK)
    {
        ComPtr<IPropertyBag> properties;
        if (SUCCEEDED(device->BindToStorage(nullptr, nullptr, IID_PPV_ARGS(&properties))))
        {
            VARIANT name, path;
            VariantInit(&name);
            VariantInit(&path);
            if (SUCCEEDED(properties->Read(L"FriendlyName", &name, nullptr)) && name.vt == VT_BSTR &&
                SUCCEEDED(properties->Read(L"DevicePath", &path, nullptr)) && path.vt == VT_BSTR)
            {
                if (*count < capacity)
                {
                    CameraInfo& item = items[*count];
                    ZeroMemory(&item, sizeof(item));
                    if (wcsncpy_s(item.name, name.bstrVal, _TRUNCATE) != 0 ||
                        wcsncpy_s(item.path, path.bstrVal, _TRUNCATE) != 0)
                        result = HRESULT_FROM_WIN32(ERROR_INSUFFICIENT_BUFFER);
                }
                ++*count;
            }
            VariantClear(&name);
            VariantClear(&path);
        }
        device.Reset();
    }
    return *count > capacity ? HRESULT_FROM_WIN32(ERROR_INSUFFICIENT_BUFFER) : result;
}

int LB_CameraOpen(const wchar_t* path, void** handle, int* width, int* height, double* fps)
{
    if (!path || !handle || !width || !height || !fps) return E_INVALIDARG;
    *handle = nullptr;
    *width = *height = 0;
    *fps = 0;
    auto camera = std::make_unique<Camera>();
    if (FAILED(camera->apartment.Check())) return camera->apartment.Check();
    HRESULT hr = CoCreateInstance(CLSID_FilterGraph, nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(&camera->graph));
    if (FAILED(hr)) return hr;
    hr = CoCreateInstance(CLSID_CaptureGraphBuilder2, nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(&camera->builder));
    if (FAILED(hr)) return hr;
    camera->builder->SetFiltergraph(camera->graph.Get());
    hr = BindCamera(path, &camera->source);
    if (FAILED(hr)) return hr;
    camera->source.As(&camera->settings);
    hr = camera->graph->AddFilter(camera->source.Get(), L"Sinden camera");
    if (FAILED(hr)) return hr;
    hr = Configure(*camera, *fps);
    if (FAILED(hr)) return hr;
    hr = CoCreateInstance(GrabberClass, nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(&camera->grabberFilter));
    if (FAILED(hr)) return hr;
    hr = camera->grabberFilter.As(&camera->grabber);
    if (FAILED(hr)) return hr;
    AM_MEDIA_TYPE desired = {};
    desired.majortype = MEDIATYPE_Video;
    desired.subtype = MEDIASUBTYPE_RGB32;
    desired.formattype = FORMAT_VideoInfo;
    hr = camera->grabber->SetMediaType(&desired);
    if (FAILED(hr)) return hr;
    camera->graph->AddFilter(camera->grabberFilter.Get(), L"Capture frames");
    hr = CoCreateInstance(NullRendererClass, nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(&camera->sink));
    if (FAILED(hr)) return hr;
    camera->graph->AddFilter(camera->sink.Get(), L"Null renderer");
    hr = camera->builder->RenderStream(&PIN_CATEGORY_CAPTURE, &MEDIATYPE_Video,
        camera->source.Get(), camera->grabberFilter.Get(), camera->sink.Get());
    if (FAILED(hr)) return hr;
    AM_MEDIA_TYPE actual = {};
    hr = camera->grabber->GetConnectedMediaType(&actual);
    if (FAILED(hr)) return hr;
    BITMAPINFOHEADER* bitmap = BitmapHeader(actual);
    if (!bitmap || bitmap->biBitCount != 32 || bitmap->biWidth <= 0 || bitmap->biWidth > 1280 ||
        std::abs(bitmap->biHeight) <= 0 || std::abs(bitmap->biHeight) > 720)
    {
        FreeMediaType(actual);
        return VFW_E_INVALIDMEDIATYPE;
    }
    camera->width = bitmap->biWidth;
    camera->height = std::abs(bitmap->biHeight);
    camera->bottomUp = bitmap->biHeight > 0;
    FreeMediaType(actual);
    camera->frames.Attach(new Frames());
    if (!camera->frames->ready) return HRESULT_FROM_WIN32(GetLastError());
    camera->frames->pixels.resize(static_cast<size_t>(camera->width) * camera->height * 4);
    hr = camera->grabber->SetCallback(camera->frames.Get(), 1);
    if (FAILED(hr)) return hr;
    hr = camera->graph.As(&camera->control);
    if (FAILED(hr)) return hr;
    ComPtr<IMediaFilter> media;
    if (SUCCEEDED(camera->graph.As(&media))) media->SetSyncSource(nullptr);
    hr = camera->control->Run();
    if (FAILED(hr)) return hr;
    *width = camera->width;
    *height = camera->height;
    *handle = camera.release();
    return S_OK;
}

int LB_CameraRead(void* handle, uint8_t* bgra, int capacity, int64_t* timestamp)
{
    int64_t receivedTicks;
    return LB_CameraReadTimed(handle, bgra, capacity, timestamp, &receivedTicks);
}

// Return the same frame's arrival timestamp so transfer/detection time counts toward freshness.
int LB_CameraReadTimed(void* handle, uint8_t* bgra, int capacity, int64_t* timestamp, int64_t* receivedTicks)
{
    Camera* camera = static_cast<Camera*>(handle);
    if (!camera || !bgra || !timestamp || !receivedTicks || camera->thread != GetCurrentThreadId()) return E_INVALIDARG;
    if (capacity < camera->width * camera->height * 4) return HRESULT_FROM_WIN32(ERROR_INSUFFICIENT_BUFFER);
    DWORD waited = WaitForSingleObject(camera->frames->ready, 5000);
    if (waited != WAIT_OBJECT_0) return HRESULT_FROM_WIN32(waited == WAIT_TIMEOUT ? ERROR_TIMEOUT : GetLastError());
    if (camera->frames->cancelled.load()) return HRESULT_FROM_WIN32(ERROR_CANCELLED);
    std::lock_guard<std::mutex> lock(camera->frames->mutex);
    if (FAILED(camera->frames->failure)) return camera->frames->failure;
    for (int y = 0; y < camera->height; ++y)
    {
        int sourceY = camera->bottomUp ? camera->height - 1 - y : y;
        BYTE* row = bgra + static_cast<size_t>(y) * camera->width * 4;
        std::memcpy(row, camera->frames->pixels.data() + static_cast<size_t>(sourceY) * camera->width * 4, camera->width * 4);
        for (int x = 0; x < camera->width; ++x) row[x * 4 + 3] = 255;
    }
    *timestamp = camera->frames->timestamp;
    *receivedTicks = camera->frames->receivedTicks;
    ResetEvent(camera->frames->ready);
    return S_OK;
}

int LB_CameraCancel(void* handle)
{
    Camera* camera = static_cast<Camera*>(handle);
    if (!camera || !camera->frames) return E_INVALIDARG;
    camera->frames->cancelled.store(true);
    SetEvent(camera->frames->ready);
    return S_OK;
}

int LB_CameraGetExposure(void* handle, int* value, int* flags)
{
    Camera* camera = static_cast<Camera*>(handle);
    if (!camera || !value || !flags || camera->thread != GetCurrentThreadId()) return E_INVALIDARG;
    if (!camera->settings) return E_NOINTERFACE;
    LONG exposure = 0, mode = 0;
    HRESULT hr = camera->settings->Get(CameraControl_Exposure, &exposure, &mode);
    if (SUCCEEDED(hr)) { *value = exposure; *flags = mode; }
    return hr;
}

int LB_CameraSetExposure(void* handle, int value)
{
    Camera* camera = static_cast<Camera*>(handle);
    if (!camera || camera->thread != GetCurrentThreadId() || value < -13 || value > -5) return E_INVALIDARG;
    if (!camera->settings) return E_NOINTERFACE;
    LONG oldValue = 0, oldFlags = 0;
    HRESULT hr = camera->settings->Get(CameraControl_Exposure, &oldValue, &oldFlags);
    if (FAILED(hr)) return hr;
    hr = camera->settings->Set(CameraControl_Exposure, value, CameraControl_Flags_Manual);
    if (SUCCEEDED(hr) && !camera->restoreExposure)
    {
        camera->oldExposure = oldValue;
        camera->oldFlags = oldFlags;
        camera->restoreExposure = true;
    }
    return hr;
}

void LB_CameraClose(void* handle) { delete static_cast<Camera*>(handle); }
