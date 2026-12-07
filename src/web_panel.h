// WiFi access point + web control panel (mode 1) + WebSocket protocol.
//   browser -> robot:  J,x,y   joystick (-1..1; y up = forward, x right = turn right)
//                      M,0|1   mode RC / AUTO          A,1  arm        S  stop (disarm)
//                      P,name,value  live parameter    SAVE  store parameters in flash      GET  send parameters
//   robot -> browser:  T,tilt_deg,speed,u,state,mode,vbat,linepos,lost      (10 Hz)
//                      D,name,value,min,max                                   (parameter list)
#pragma once
void webPanelBegin();
void webPanelLoop();        // call from loop()
