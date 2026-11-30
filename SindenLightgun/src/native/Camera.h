#pragma once
#include <cstdint>

struct CameraInfo
{
    wchar_t name[256];
    wchar_t path[1024];
};

extern "C"
{
    __declspec(dllexport) int __cdecl LB_CameraEnumerate(CameraInfo* items, int capacity, int* count);
    __declspec(dllexport) int __cdecl LB_CameraOpen(const wchar_t* path, void** handle, int* width, int* height, double* fps);
    __declspec(dllexport) int __cdecl LB_CameraRead(void* handle, uint8_t* bgra, int capacity, int64_t* timestamp);
    __declspec(dllexport) int __cdecl LB_CameraReadTimed(void* handle, uint8_t* bgra, int capacity, int64_t* timestamp, int64_t* receivedTicks);
    __declspec(dllexport) int __cdecl LB_CameraCancel(void* handle);
    __declspec(dllexport) int __cdecl LB_CameraGetExposure(void* handle, int* value, int* flags);
    __declspec(dllexport) int __cdecl LB_CameraSetExposure(void* handle, int value);
    __declspec(dllexport) void __cdecl LB_CameraClose(void* handle);
}
