/**
  ******************************************************************************
  * @file    tuning_cmd.h
  * @brief   ASCII command parser for the runtime tuning block.
  *
  * Lines arrive over the USB CDC OUT endpoint, '\n' terminated, and mutate
  * g_tuning (see tuning.h).  Call tuning_cmd_poll() from the main loop between
  * hits; it never blocks and never writes to the binary hit stream.
  ******************************************************************************
  */
#ifndef TUNING_CMD_H
#define TUNING_CMD_H

#ifdef __cplusplus
extern "C" {
#endif

/** Drain the USB command ring and apply any complete lines. */
void tuning_cmd_poll(void);

#ifdef __cplusplus
}
#endif

#endif /* TUNING_CMD_H */
