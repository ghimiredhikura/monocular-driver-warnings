# Evaluation protocol

The [paper](https://ghimiredeepak.com.np/assets/docs/monocular-driver-warnings.pdf) describes the calibration and warning rules. The [recorded results](../results/) include a desktop highway log, the two ARM configurations and the intermediate timing pass. Run `python3 tools/results.py` to check the published numbers without external data.

## Inputs

The three public clips are prepared by `tools/prepare.py`. The original highway camera recording and the derived controlled input are kept outside this repository. [Input hashes](../results/video-hashes.txt) identify the exact files used. Different FFmpeg builds can change container hashes. For the original experiment, provide the highway file at `archive/fcw/fcw_sample.avi`.

From the Windows repository root, generate a raw 175-frame FFV1 sequence and a separate annotated preview:

```powershell
.\bin\DriverAssist.exe --start-input controlled.avi
.\bin\DriverAssist.exe --start-check preview.avi
```

The generator takes highway frame 932, freezes the roadside and shrinks the lead-vehicle patch from scale 1.00 to 0.77 over 2.50–4.50 s. Only the raw sequence enters the headless benchmark. A single notification begins at frame index 93 (zero-based) at 25 fps.

![Controlled departure notification](departure.jpg)

## ARM runs

From `archive/fcw`, run the following after building with `make -C headless` from the repository root. The fourth and fifth inputs require the original highway file.

```sh
for mode in reference sequential-edge edge; do
  flag=""
  if [ "$mode" != reference ]; then flag="--$mode"; fi
  for spec in 'solidWhiteRight 221' 'solidYellowLeft 681' 'challenge 251'; do
    set -- $spec
    ../../headless/bench "../../data/$1.avi" "$1-$mode" "$2" $flag
  done
  ../../headless/bench fcw_sample.avi "highway-$mode" 1805 $flag
  ../../headless/bench ../../controlled.avi "controlled-$mode" 175 $flag
done
```

Repeat reference and edge passes with distinct output prefixes. The first reference and queued passes ran in the order controlled, white, yellow, challenge, highway for the queued runs, and white, yellow, challenge, highway, controlled for the reference. The second reference pass reversed the queued order for the road clips. The board used the on-demand governor with a four-thread OpenCV limit. Temperature and frequency limits can affect throughput.

The console reports the prefix, frame count, elapsed seconds, throughput and source fps. The CSV contains one row per frame. **ms** covers resizing and analysis. **lead** and **lanes** indicate an accepted lead and valid lane pair. **fcw**, **ldw** and **start** record active warning states. Count rising edges for departure events. Throughput includes reading and decoding, with model loading and CSV export outside the measured interval.

## Desktop comparison

The desktop replay uses full-frame resizing and a full cascade search for each frame. The [framewise baseline](../tests/baseline.cpp) is a separate Windows program. Compile it with the same OpenCV 4.0.1 headers and `opencv_world401.lib`, then run it from the directory containing the highway file and cascade with `ffmpeg.exe` on PATH. It counts frames containing any accepted vehicle and frames containing any estimate below 8 m. The desktop and ARM builds use different OpenCV versions and compilers.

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
