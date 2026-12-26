# Monocular Driver Warnings on Embedded Hardware

**Deepak Ghimire** · Korea Electronics Technology Institute (KETI), Seongnam, Republic of Korea

[Paper (PDF)](https://ghimiredeepak.com.np/assets/docs/monocular-driver-warnings.pdf) · [Video demonstrations](https://ghimiredeepak.com.np/case-studies/driver-assistance.html) · [नेपाली](https://ghimiredeepak.com.np/ne/case-studies/driver-assistance.html) · [Releases](https://github.com/ghimiredhikura/monocular-driver-warnings/releases)

I developed this C++17 and OpenCV system for dashcams and phones in 2017–2018. One camera tracks the vehicle ahead, estimates lane drift and signals when a stopped lead vehicle moves off.

![Highway replay with lane boundaries, lead vehicle and warning states](docs/highway.jpg)

## Raspberry Pi 3B+ results

| Road sequence | Frames | Original fps | Optimized fps |
|---|---:|---:|---:|
| Highway | 1,805 | 7.2 | 14.0 |
| White marking | 221 | 11.4 | 24.0 |
| Yellow marking | 681 | 11.2 | 22.7 |
| Challenge | 251 | 9.9 | 18.8 |

The optimized pipeline narrows the search area and decodes the next frame in parallel. Both versions agreed on lane availability for all 2,958 frames.

## Run

Use `python3 tools/results.py` to verify the published numbers from the included logs. For video playback, follow the [Windows and Raspberry Pi setup](docs/setup.md).

[Evaluation protocol and limitations](docs/evaluation.md) · [Vehicle detector](archive/fcw/cascade_fcw.xml) · [Citation](CITATION.cff)
