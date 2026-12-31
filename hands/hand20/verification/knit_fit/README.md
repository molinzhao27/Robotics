# `hand20.verification.knit_fit` (`knit-fit92`)

Independent 1:1 SVG + PDF measurement of `knit90` (`form74` + `passive_true_cuff80` adaptations), swapped-form rejection, and retained `knit81`/`knit76` negative controls.

- **Standalone regression test (zero external snapshots/env):**
  ```bash
  PY=/path/to/venv/bin/python "$PY" -B -m pytest -v hand20/verification/knit_fit/test_knit_fit.py
  ```
- **Full 6-way live audit on 1 core (`nice 15`, `timeout`):**
  ```bash
  PY=/path/to/venv/bin/python ONE_THREAD=/path/to/one_thread.py \
  KNIT90_DIR=/path/to/knit90 KNIT81_DIR=/path/to/knit81 KNIT76_DIR=/path/to/knit76 \
  FORM74_DIR=/path/to/form74/staged TRUE_CUFF_DIR=/path/to/true-cuff80/out BASE91_DIR=/path/to/base91/hand20 \
  bash hand20/verification/knit_fit/reproduce_knit_fit92.sh
  ```
