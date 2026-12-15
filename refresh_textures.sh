#!/bin/sh

for PNG in tex*.png; do
    echo ${PNG}
    ./convert_tex.py ${PNG}
done
mv tex*.bin engine-pebble/resources/
