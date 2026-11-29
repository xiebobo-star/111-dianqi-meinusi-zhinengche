These eight 188 × 120 grayscale frames (22,560 bytes each, row-major uint8)
come from the user's two reference captures:

`D:/new/2026-race-team-13 (2)/2026-race-team-13/firmware/fire/recordings/拍照_2026-11-27_20-58-21_COM12_460800/snap_01` and `snap_02`.

Frames were extracted from `gray.bin` using `frames.csv` offsets and lengths.
They contain the original camera pixels, without the handwritten red annotations.
`snap_01_f2.gray` corresponds to the first supplied photo; `snap_02_f0.gray`
corresponds to the second. The neighboring frames exercise normal image variation.

Run with a GCC-compatible compiler:

```text
python tests/run_abc_tests.py --output <temporary directory outside the ADS project> --cc <gcc executable>
```

The runner also uses the existing recordings in this project for 48 negative frames
and the actual entry-mouth frame, tests missing A/B/C and opposite-side openings,
and checks the default CPU0 entry gate at multiple headings with/without a usable IMU.
