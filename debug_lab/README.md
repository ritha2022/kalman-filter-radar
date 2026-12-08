# Debug lab: find three planted bugs

`buggy_kalman.py` is the tracker with **three bugs**. `check.py` prints symptoms, not causes.

```bash
PYTHONPATH=src python debug_lab/check.py
```

Your job is to make the BUGGY column match the REFERENCE column by editing `buggy_kalman.py`.

## Method (use it on every bug, at work too)

1. **Read the symptom as a number**, not a feeling. Which metric is off, by how much?
2. **Write one hypothesis** that predicts that number. "If X is wrong, then Y should be huge."
3. **Run the smallest experiment** that confirms or kills it (print one value, not twenty).
4. **Fix exactly one thing**, then re-run the checker.
5. **Expect the next bug to appear.** Bugs hide each other. A fix that changes the symptoms is progress, not a failure.
6. **Add a test** that would have caught it.

Do not diff against `kalman.py`; that skips the lesson. When finished, or truly stuck, open `SOLUTIONS.md`.

## Self-check questions

- Which of the three bugs could you not see at the start? Why?
- For each bug, which line of the report first pointed at it?
- Which test in `tests/` would have caught it?
