#!/bin/sh

for PNG in tex*.png; do
    ./convert_tex.py ${PNG}
done
mv tex*.bin engine-pebble/resources/
