# terminal 0: clean old processes
pkill -f espfc_sitl || true
pkill -f espfc_gz_bridge || true

# terminal 1
cd /home/armesis/esp-fc/esp-fc
GZ_SIM_RESOURCE_PATH=$PWD/sim gz sim -r sim/model/my_world.sdf

# terminal 2
cd /home/armesis/esp-fc/esp-fc
./build/espfc_sitl

# terminal 3
cd /home/armesis/esp-fc/esp-fc
./build/espfc_gz_bridge --rc-throttle 1200 --auto-arm-after 4


# terminal A
GZ_SIM_RESOURCE_PATH=$PWD/sim gz sim -r sim/model/my_world.sdf

# terminal B
./build/espfc_sitl

# terminal C
./build/espfc_gz_bridge --rc-throttle 1650 --auto-arm-after 4

./build/espfc_gz_bridge --rc-throttle 1700 --auto-arm-after 4 --motor-max-rad-s 2000

gz topic -t /my_drone/command/motor_speed -m gz.msgs.Actuators -p 'velocity: 520 velocity: 520 velocity: 520 velocity: 520'

cd /home/armesis/esp-fc/esp-fc
./sim/launch_all.sh

./sim/launch_all.sh --mode qgc
./sim/launch_all.sh --mode autoarm --rc-throttle 1200 --auto-arm-after 4
