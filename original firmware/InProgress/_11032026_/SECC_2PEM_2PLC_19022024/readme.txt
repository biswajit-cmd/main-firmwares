1. Autocharge update.
2. To update the code for bypass charging operation using RFID or remote and give direct operation of modules and contactors using teraterm.
3. PowerLimit alarm bypassed.
4. Tonhe DC-DC module interfaced.
5. Data logging updated in the code
6. Charging duration update in summary. 
7. Demand based module operation implemented. IMD issue resolved.
8. RS485 based IMD interfacing done.  
9. Tonhe and maxwell rectifier interfaced in the code and tested on charger. 
10. Reduce the gun detection timing. 
11. Add energy loss between meter communication break and meter communication failure and send in the meter data to the OCPP server for accurate billing.
12. Check PLCdeadcounter for >2 times then give plcerror.
13. Allow rate reset once rate is set. After both the GUNS are disconnected it will ask to reset. Once set the only way to reset is by removing all the guns.  
14. HMI message request made conditional like charging parameter send during charging only, charging summary send after charging complete that too till it is shown on the HMI etc. This is to reduce HMI data update time. 
15. Added Group no. update for both the rectifier modules from tera term.
16. Added AC Contactor OFF, DC Contactor OFF, DC2 Contactor OFF from tera term.
17. Managed the debug information send to teraterm for smooth operation of the code.
18. WatchDogTimer implementation. 
19. Charging Mode added for both guns (Charging Mode 1 => Amount based charging, Charging Mode 2 => Unit based charging)
20. Bug - Controller stuck on module communication break then recover. Possible reason - Unhandled interrupt on rectifier CAN. Possible solution - handled the interrupt by trying to send the message again. 
21. Convert Elmeasure data in Watts, VAR and VA to kW, kVAR and kVA.
22. ChargingSummary InitialSOC, FinalSOC and Session energy consumption added for both the guns
23. 500ms waiting time for meter interrupt to receive and check the first 20 indexes of the meter response array for misalignment of the response data.
24. Overcurrent added for both guns.
25. Temperature issue checked and resolved.
26. DWIN HMI interfaced with C1.
27. Selec and Elmeasure make implemented for AC and DC meter.
28. All LPUART changed from polling to transfer interrupt. 
29. Remove AC contactor bypass.
30. RFID tapped status display on HMI timeout 10sec.
31. Rectified the PLC communication issue on communication break then recover situation. 
32. Added input operations.
33. Added USB teraterm application routine. 
34. tempearture read enable flag added.
35. Disable all communication except PLC and PEM communication when charger and vehicle at preparing state.  