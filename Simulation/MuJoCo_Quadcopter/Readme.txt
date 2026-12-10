
../Tools/autotest/sim_vehicle.py -v ArduCopter --model=json:127.0.0.1 --console --map -w --add-param-file=<path to project>URC_26-27/Simulation/MuJoCo_Quadcopter/quad.param --out=127.0.0.1:14551


--add-param-file contains fixes for "AP: PreArm: Motors: Check frame class and type"
--out=127.0.0.1:14551 is for the fly_mission.py script to connect to the simulator. The default port is 14550, but this can be changed in the fly_mission.py script.


# ArduPilot commands

Turn on the motors with the following commands in the MAVProxy console:
```
arm throttle
rc 3 1300
```

Lift to x meters with the following command in the MAVProxy console:
Note: wait for `AP: EKF3 IMU0 is using GPS AP: EKF3 IMU1 is using GPS` before running mode GUIDED
```
mode GUIDED
takeoff x
```

While still in GUIDED mode, you can move the quadcopter with the following commands in the MAVProxy console:
```
position 0 0 -5
position 5 0 -5
position 5 5 -5
position 0 5 -5
```

land with the following command in the MAVProxy console:
```
mode LAND
```


Return to takeoff point and land:
```
mode RTL
```


```bash
   sim_vehicle.py -v Rover -f JSON --model JSON -w --add-param-file=rover.parm --out=udp:127.0.0.1:14551
```
