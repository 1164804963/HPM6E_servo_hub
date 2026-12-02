#ifndef SERVO_ECAT_SYNC_H
#define SERVO_ECAT_SYNC_H

/* SSC calls this after handling a DC Sync0 event. */
void servo_ecat_on_sync0(void);
/* Hardware ESC SYNC0 / PDI hooks for 10kHz position timer phase-locking (Y01 BspCyclicSync). */
void servo_ecat_on_sync0_hw(void);
void servo_ecat_on_pdi_hw(void);
/* The HPM position tick calls this immediately before PosSpeedLoopCtrl. */
void servo_ecat_latch_target(void);

#endif /* SERVO_ECAT_SYNC_H */
