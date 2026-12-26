# Build and run the driver warnings

## Quick start

Clone the repository and run the commands from its root. Python 3 and FFmpeg prepare the public videos. The [Udacity test set](https://github.com/udacity/CarND-LaneLines-P1/tree/3cd9c6ab0a5e0e68a110241804b8fd2e13e02af0/test_videos) is fetched at a fixed revision and converted to lossless FFV1 for consistent decoding. The script prints the input hashes for comparison with the paper.

```sh
git clone https://github.com/ghimiredhikura/monocular-driver-warnings.git
cd monocular-driver-warnings
python3 tools/prepare.py
python3 tools/results.py
```

The second script recomputes Table 2 and checks the recorded warning states. It can run independently of the video download.

### Raspberry Pi / Debian

Tested on a Raspberry Pi 3 Model B+ with 64-bit Debian 13, GCC 14.2 and OpenCV 4.10. The benchmark processes every frame in order without a GUI.

```sh
sudo apt install g++ make python3 ffmpeg libopencv-imgproc-dev libopencv-objdetect-dev libopencv-video-dev libopencv-videoio-dev
make -C headless
cd archive/fcw
../../headless/bench ../../data/solidWhiteRight.avi white 221 --edge
```

The arguments are the input, output prefix and expected frame count. The executable reads the cascade in the working directory. Omit `--edge` for the reference path or use `--sequential-edge` for the restricted search without decoder prefetch. The [evaluation guide](evaluation.md) gives the full protocol.

### Windows

Use Visual Studio 2022 with the C++ desktop workload and OpenCV 4.0.1. Place the OpenCV build containing `include` and `x64/vc15` in `deps/opencv/build` or set the MSBuild property `OpenCVRoot` to that directory. From Developer PowerShell at the repository root, add the FFmpeg directory to PATH and prepare the clips before building.

```powershell
python tools/prepare.py
msbuild DriverAssist.sln /p:Configuration=Release /p:Platform=x64
.\bin\DriverAssist.exe --self-test
.\bin\DriverAssist.exe --input data\solidWhiteRight.avi
.\bin\DriverAssist.exe --input data\challenge.avi --batch --csv challenge.csv
```

Use **Space** to pause or resume, **N** to step and **Esc** to exit. Use `--input` with your own forward-facing video. The default input is `archive/fcw/fcw_sample.avi` if supplied locally.
