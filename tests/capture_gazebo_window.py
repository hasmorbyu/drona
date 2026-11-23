#!/usr/bin/env python3
"""Read the Gazebo X11/XWayland window only; never capture other applications."""
import argparse
import ctypes as c
import ctypes.util
import json
from pathlib import Path
import re
import subprocess
from PIL import Image


class XImage(c.Structure):
    _fields_=[('width',c.c_int),('height',c.c_int),('xoffset',c.c_int),('format',c.c_int),
        ('data',c.c_void_p),('byte_order',c.c_int),('bitmap_unit',c.c_int),
        ('bitmap_bit_order',c.c_int),('bitmap_pad',c.c_int),('depth',c.c_int),
        ('bytes_per_line',c.c_int),('bits_per_pixel',c.c_int),('red_mask',c.c_ulong),
        ('green_mask',c.c_ulong),('blue_mask',c.c_ulong)]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    if args.output.exists():parser.error('capture output must be fresh')
    tree=subprocess.check_output(['xwininfo','-root','-tree'],text=True)
    matches=re.findall(r'(0x[0-9a-f]+) "Gazebo Sim": \("gz-sim-gui" "Gazebo GUI"\)\s+(\d+)x(\d+)',tree)
    if len(matches)!=1:parser.error('exactly one Gazebo GUI window is required')
    window,width,height=matches[0];width,height=int(width),int(height)
    library=c.CDLL(ctypes.util.find_library('X11'))
    library.XOpenDisplay.restype=c.c_void_p;library.XOpenDisplay.argtypes=[c.c_char_p]
    display=library.XOpenDisplay(None)
    if not display:parser.error('X11 display unavailable')
    handler=c.CFUNCTYPE(c.c_int,c.c_void_p,c.c_void_p)(lambda a,b:0)
    library.XSetErrorHandler(handler)
    library.XGetImage.restype=c.POINTER(XImage)
    library.XGetImage.argtypes=[c.c_void_p,c.c_ulong,c.c_int,c.c_int,c.c_uint,c.c_uint,c.c_ulong,c.c_int]
    pointer=library.XGetImage(display,int(window,16),0,0,width,height,c.c_ulong(-1).value,2)
    if not pointer:parser.error('Gazebo window pixels unavailable; no screenshot claimed')
    try:
        pixels=pointer.contents
        if pixels.bits_per_pixel!=32 or pixels.byte_order!=0 or pixels.red_mask!=0xff0000:
            parser.error('unsupported X11 pixel layout')
        raw=c.string_at(pixels.data,pixels.bytes_per_line*height)
        image=Image.frombytes('RGB',(width,height),raw,'raw','BGRX',pixels.bytes_per_line)
        args.output.parent.mkdir(parents=True,exist_ok=True);image.save(args.output)
        args.output.with_suffix('.json').write_text(json.dumps({'window':window,'size':[width,height],
            'scope':'Actual Gazebo GUI window pixels; visual evidence only, not flight/map accuracy acceptance',
            'capture':'XGetImage on the matching Gazebo window; GNOME Wayland screenshot fallback'},indent=2)+'\n')
    finally:
        library.XDestroyImage.argtypes=[c.POINTER(XImage)];library.XDestroyImage(pointer)
        library.XCloseDisplay.argtypes=[c.c_void_p];library.XCloseDisplay(display)


if __name__=='__main__':main()
