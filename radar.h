// Part of readsb, a Mode-S/ADSB/TIS message decoder.
//
// radar.h: terminal radar view (--radar)
//
// This file is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// any later version.

#ifndef RADAR_H
#define RADAR_H

// parse "<deg>" (magnetic compass) or "<deg>T" (true north), returns 0 on success
int radarSetAntenna(const char *arg);

void radarInit(void);
void radarShow(void);
int radarWait(void); // milliseconds until radarShow() has something to do
void radarCleanup(void);

#endif
