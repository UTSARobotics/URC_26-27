# Use the Makefile

- all
- build
- rebuild
- run
- test
- clean
- reset-eeprom
- help

# IGNORE

For C++ compilation

```
MJ_PKG=$(python3 -c "import mujoco, os; print(os.path.dirname(mujoco.__file__))")
MJ_SO=$(ls "$MJ_PKG"/libmujoco.so* | head -n 1)

g++ -O3 -std=c++17 mujoco_physics_bridge.cpp \
    -I"$MJ_PKG/include" \
    "$MJ_SO" \
    -Wl,-rpath,"$MJ_PKG" \
    -lpthread -lrt \
    -o mujoco_physics_bridge

./start_combined_sim.sh
```
