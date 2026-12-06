# Installing QGroundControl 

## Adapted from [Intelligent Quads](https://github.com/Intelligent-Quads/iq_tutorials/blob/master/docs/installing_gazebo_arduplugin.md)


### Key Features:

- Full setup/configuration of ArduPilot and PX4 Pro powered vehicles.
- Flight support for vehicles running PX4 and ArduPilot (or any other autopilot that communicates using the MAVLink protocol).
- Mission planning for autonomous flight.
- Flight map display showing vehicle position, flight track, waypoints and vehicle instruments.
- Video streaming with instrument display overlays.
- Support for managing multiple vehicles.
- QGC runs on Windows, OS X, Linux platforms, iOS and Android devices.

for more detailed information please visit http://qgroundcontrol.com/

## Install QGroundControl for Ubuntu Linux 16.04 LTS or later:

Add current user accout to dialout group and remove modemmanager
```
sudo usermod -a -G dialout $USER
sudo apt-get remove modemmanager
```

Download the simulator's QGroundControl into the repo's `QGroundControl/` folder,
where the simulator looks for it (`QGC_PATH` in `simulator/config.py`). It is QGC
v4.4.0 rebuilt without two modal dialogs that get in the way of simulations:
"New Version Available" and "Connected to Vehicle N" (one per extra vehicle).
The patch and the build script are in `tools/qgc/`.
```
mkdir -p QGroundControl
wget https://github.com/4belito/uav-cyber-sim/releases/download/qgc-v4.4.0-uav/QGroundControl.AppImage \
    -O QGroundControl/QGroundControl.AppImage
```
Change permissions and run 
```
chmod +x QGroundControl/QGroundControl.AppImage
./QGroundControl/QGroundControl.AppImage  (or double click)
```

## Run SITL and connect with Q Ground

```
cd ~/ardupilot/ArduCopter/
sim_vehicle.py
```

