# PCSX2-SindenLightgun

An unofficial Windows x64 build of PCSX2 2.8.2 with integrated Sinden Lightgun support.

**You do not need to download SindenLightgunSoftwareRelease separately or run the official `Lightgun.exe`.** Camera tracking, gun input, and the tracking border are handled directly by this build.

This project is not affiliated with the official PCSX2 or Sinden projects.

## Features

- **Direct Sinden Lightgun support**  
  Camera capture, trigger input, and gun buttons are handled by the integrated Sinden component.

- **Tracking border and partial-border tracking**  
  A white tracking border is drawn outside the game image. Coded gaps help identify visible border segments and continue tracking when part of the border leaves the camera’s view. Partial tracking depends on the visible segments and the previously established screen geometry.

- **Aim adjustment and stabilization**  
  Includes a camera preview for aim setup, aim offset adjustment, lens distortion handling, and adaptive filtering to reduce jitter while following movement.

- **GunCon2 and Hyper Blaster support**  
  Select GunCon2 or Hyper Blaster in PCSX2’s Controller Settings. Gun aim, trigger, and button inputs are passed directly to the selected emulated device, without using mouse emulation. Evasion and crouching controls are also supported in *The Keisatsukan: Shinjuku 24 Hours* and *Police 24/7*.

- **Integrated settings**  
  The “Sinden Lightgun 1” and “Sinden Lightgun 2” pages in PCSX2’s Controller Settings provide connection status, aim setup, and configurable trigger, button, and directional-pad mappings.

- **Widescreen patch additions and fixes**  
  Includes additional and revised widescreen patches for selected lightgun titles and regional versions. Depending on the game, these adjust projection, aiming, visibility at the screen edges, cinematic masks, and split-screen behavior.

## Download

Download the Windows x64 `.7z` archive from [Releases](https://github.com/theox999/PCSX2-SindenLightgun/releases), extract it, and run `pcsx2-qt.exe`. No separate .NET runtime installation is required.

BIOS and game files are not included.

## Initial aim setup

1. **Calibrate once per gun in PCSX2.** For the initial setup, open PCSX2's Controller Settings, select the appropriate "Sinden Lightgun 1" or "Sinden Lightgun 2" page, and open **Aim Setup**. Select **Start calibration**, aim at the center of each of the five targets and pull the trigger, then select **Save** when calibration is complete. The correction is saved separately for each physical gun and loaded automatically on subsequent use, so you do not need to repeat this step each time you play or switch games.
2. **Calibrate inside each game as well.** After saving the initial setup, launch your game and complete the aim calibration in the game's own settings or calibration screen, if provided. Follow the game's on-screen instructions.

**Both steps are important.** PCSX2's Aim Setup saves the gun's camera-to-aim correction; it does not replace the game's own aim calibration.

---

# PCSX2

![Windows Build Status](https://img.shields.io/github/actions/workflow/status/PCSX2/pcsx2/windows_build_matrix.yml?label=%F0%9F%96%A5%EF%B8%8F%20Windows%20Builds)
![Linux Build Status](https://img.shields.io/github/actions/workflow/status/PCSX2/pcsx2/linux_build_matrix.yml?label=%F0%9F%90%A7%20Linux%20Builds)
![MacOS Build Status](https://img.shields.io/github/actions/workflow/status/PCSX2/pcsx2/macos_build_matrix.yml?label=%F0%9F%8D%8E%20MacOS%20Builds)
[![Codacy Badge](https://app.codacy.com/project/badge/Grade/1f7c0d75fec74d6daa6adb084e5b4f71)](https://app.codacy.com/gh/PCSX2/pcsx2/dashboard?utm_source=github.com&utm_medium=referral&utm_content=PCSX2/pcsx2&utm_campaign=Badge_Grade)
[![Discord Server](https://img.shields.io/discord/309643527816609793?color=%235CA8FA&label=PCSX2%20Discord&logo=discord&logoColor=white)](https://discord.com/invite/TCz3t9k)

PCSX2 is a free and open-source PlayStation 2 (PS2) emulator. Its purpose is to emulate the PS2's hardware, using a combination of MIPS CPU [Interpreters](<https://en.wikipedia.org/wiki/Interpreter_(computing)>), [Recompilers](https://en.wikipedia.org/wiki/Dynamic_recompilation) and a [Virtual Machine](https://en.wikipedia.org/wiki/Virtual_machine) which manages hardware states and PS2 system memory. This allows you to play PS2 games on your PC, with many additional features and benefits.

## Project Details

PCSX2 has been in development for more than 20 years. Past versions could only run a few public domain game demos, but newer versions can run most games at full speed, including popular titles such as Final Fantasy X and Devil May Cry 3. Visit the [PCSX2 compatibility list](https://pcsx2.net/compat/) to check the latest compatibility status of games (with more than 2500 titles tested).

Installers and binaries for both stable and nightly builds are available from [our website](https://pcsx2.net/downloads/).

## System Requirements

PCSX2 supports Windows, Linux, and Mac platforms. Our [setup documentation page](https://pcsx2.net/docs/setup/requirements) contains additional details on software and hardware requirements.

Please note that a BIOS dump from a legitimately-owned PS2 console is required to use the emulator. For more information, visit [this page](https://pcsx2.net/docs/setup/bios/).

## Contributing / Building

PCSX2 supports translation into other languages using [Crowdin](https://crowdin.com/project/pcsx2-emulator).

See the [Contribution Guide](https://pcsx2.net/docs/contributing/) for more info on how to contribute.
