# GM6020 Recruit Task

This project is the hands-on exercise for spinning the GM6020 off CAN1 on the Type-C training board. Use `Src/main.c` as your template and complete the TODO blocks.

## What to implement
1. **Motor bring-up (TODO STEP 1):** configure the GM6020 CAN filter, enable FIFO0 RX interrupts, and start CAN1 so current commands reach the motor. Reference `gm6020_driver.c/h` plus the HAL-generated CAN helpers for function signatures.
2. **Main loop work (TODO STEPs 2–4):** periodically resend the same current command, blink the heartbeat LED, and emit the parsed feedback via `GM6020_PrintFeedback()`/`Debug_Print()`.
3. **Helper sections (TODO STEPs 5–6):** finish the CAN FIFO callback for feedback parsing and fill in `GM6020_PrintFeedback()`. The `Debug_Print()` helper is already implemented.
4. **Error handling:** ignore `Error_Handler()`; assume the HAL calls succeed for this exercise.

Lean on `gm6020_driver.c/h` and the HAL library sources when you are unsure. If anything is confusing, reach out—team leads have the filled-out answer key and can provide hints or snippets when you get stuck.
