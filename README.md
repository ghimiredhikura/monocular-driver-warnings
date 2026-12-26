# Monocular Driver Warnings on Embedded Hardware

**Deepak Ghimire** · Korea Electronics Technology Institute (KETI), Seongnam, Republic of Korea

[Paper (PDF)](https://ghimiredeepak.com.np/assets/docs/monocular-driver-warnings.pdf) · [Video demonstrations](https://ghimiredeepak.com.np/case-studies/driver-assistance.html) · [नेपाली](https://ghimiredeepak.com.np/ne/case-studies/driver-assistance.html) · [Releases](https://github.com/ghimiredhikura/monocular-driver-warnings/releases)

One forward-facing camera supplies three warnings. A Haar cascade estimates the distance to the vehicle ahead from its image width. A lane tracker measures lateral offset, and roadside optical flow checks whether the camera vehicle is stationary before a lead-vehicle departure alert can fire.

![Highway replay showing the lead vehicle, lane boundaries and warning states](docs/highway.jpg)

The project began in 2017–2018 for dashcams and Android handsets. This release provides the **C++17 / OpenCV** desktop and headless ARM implementations evaluated in the paper, including the [20-stage vehicle cascade](archive/fcw/cascade_fcw.xml).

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

The arguments are the input, output prefix and expected frame count. The executable reads the cascade in the working directory. Omit `--edge` for the reference path or use `--sequential-edge` for the restricted search without decoder prefetch. The [evaluation guide](docs/evaluation.md) gives the full protocol.

### Windows

Use Visual Studio 2022 with the C++ desktop workload and OpenCV 4.0.1. Place the OpenCV build containing `include` and `x64/vc15` in `deps/opencv/build` or set the MSBuild property `OpenCVRoot` to that directory. From a Developer PowerShell at the repository root:

```powershell
msbuild DriverAssist.sln /p:Configuration=Release /p:Platform=x64
.\bin\DriverAssist.exe --self-test
.\bin\DriverAssist.exe --input data\solidWhiteRight.avi
.\bin\DriverAssist.exe --input data\challenge.avi --batch --csv challenge.csv
```

Use **Space** to pause or resume, **N** to step and **Esc** to exit. Use `--input` with your own forward-facing video. The default input is `archive/fcw/fcw_sample.avi` if supplied locally.

## Results on the Pi 3B+

Throughput includes decoding and all three warning functions. Reference and queued rates pool two passes per clip. The middle column is a single pass with cropped resizing and restricted scale search.

| Sequence | Frames | Reference (fps) | Crop/search (fps) | Queued (fps) | Gain |
|:--|--:|--:|--:|--:|--:|
| April highway | 1,805 | 7.2 | 10.9 | 14.0 | 1.94× |
| White marking | 221 | 11.4 | 20.6 | 24.0 | 2.11× |
| Yellow marking | 681 | 11.2 | 19.6 | 22.7 | 2.02× |
| Challenge | 251 | 9.9 | 16.2 | 18.8 | 1.90× |

The optimized path retains all four highway proximity intervals, with a maximum onset shift of two frames. Active warning frames overlap on 491 of 498 frames where either Pi mode warns. Both modes agree on lane availability for all 2,958 road frames. Throughput remains below the 25–30 fps source rates.

[Controlled lead departure](https://ghimiredeepak.com.np/assets/videos/projects/driver-assistance/start-check.mp4) · The alert appears once at 3.72 s, 1.22 s after the imposed motion begins.

## Scope

The fixed image geometry and width-to-range calibration are camera-specific. FCW represents proximity. The experiments measure agreement between implementations and processing speed. The videos lack independently labelled hazards. This research prototype is for offline evaluation.

## Citation

```bibtex
@techreport{ghimire_monocular_driver_warnings,
  author      = {Deepak Ghimire},
  title       = {Monocular Driver Warnings on Embedded Hardware},
  institution = {Korea Electronics Technology Institute},
  type        = {Technical report},
  url         = {https://ghimiredeepak.com.np/assets/docs/monocular-driver-warnings.pdf}
}
```
