# P01 repeat 1

- Samples: 1000
- Events: 11
- Nominal sample interval: 10 ms
- Poll interval min/max: 10/10 ms
- Missed periods: 0
- ADC read errors: 0
- Sample overwrites: 9674
- Event overflow: 0
- Capture integrity: incomplete

The capture lasted about 106.7 s from arm to seal, exceeding the 1000-sample ring capacity of about 10 s. The CSV contains only the final 9.99 s. All 11 event records were retained, with no nFAULT EXTI event. This trial is retained for traceability and does not count as a valid repeat.

Interpret `state_bits` using the CAL00-P diagnostic code note. No VM or nFAULT timing is inferred from host command time.
