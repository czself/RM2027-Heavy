"""Compile an isolated F407 track bench image. No probe, flash or register access."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import struct
from build import BASE, HERE, INCLUDES, TARGET, run


def compile_pair(path, powered=False, *, legs=False, up32=False, trim_left=False, lead_cut=False,
                 early_cut=False, soft_left=False):
    if soft_left:
        up32=trim_left=lead_cut=early_cut=True
    if early_cut and not lead_cut:
        raise ValueError('early cut requires lead cut')
    if lead_cut and not trim_left:
        raise ValueError('lead cut requires left trim')
    if trim_left and not up32:
        raise ValueError('left trim requires up32')
    if up32 and not legs:
        raise ValueError('up32 is only valid on the supported leg bench')
    path.mkdir(exist_ok=False,parents=True)
    elf, binary = path/'ram.elf', path/'ram.bin'
    target='LEG' if legs else 'TRACK'
    run('arm-none-eabi-gcc', *TARGET, '-flto', f'-DYZ_DM_{target}_BENCH={int(powered)}',
        *(['-DYZ_LEG_UP_32'] if up32 else []),
        *(['-DYZ_LEG_TRIM_LEFT'] if trim_left else []),
        *(['-DYZ_LEG_LEAD_CUT'] if lead_cut else []),
        *(['-DYZ_LEG_EARLY_CUT'] if early_cut else []),
        *(['-DYZ_LEG_SOFT_LEFT'] if soft_left else []),
        *[f'-I{x}' for x in INCLUDES], '-T', BASE/'sram.ld',
        BASE/'dm_probe.c', BASE/'f407_ram.c', HERE/f'{target.lower()}_pair.c', HERE/'f407_track_pair.c',
        '-lm','-lc','-lgcc','-o',elf)
    if run('arm-none-eabi-nm','-u',elf):
        raise ValueError('unresolved references')
    run('arm-none-eabi-objcopy','-O','binary',elf,binary)
    data=binary.read_bytes()
    sp,reset=struct.unpack_from('<II',data)
    if sp!=0x2001fff8 or not reset&1 or not 0x20000040<=reset<0x20000000+len(data)<0x20004000:
        raise ValueError('invalid SRAM image')
    info=dict(powered=powered,policy='tracking_v5',preflight='bracketed_5',
              track_ids=[5,6],direction=[-1,1],target_codes=96,
              duration_us=360000,log_address='0x20006000',log_bytes=30784,
              size=len(data),entry=hex(reset),sha256=sha256(data).hexdigest())
    if legs:
        info=dict(powered=powered,policy='supported_up_only',leg_ids=[7,8],
                  profile_scope='bare_chassis_no_rear_gas_springs',
                  origins=[35257,28761 if trim_left else 28759 if up32 else 28754],direction=[-1,1],
                  torque_codes=[1856 if trim_left else 1829,2266],
                  target_codes=32 if up32 else 8,skew_trip_codes=4,
                  duration_us=54000 if up32 else 27000,log_address='0x20006000',log_bytes=20544,
                  size=len(data),entry=hex(reset),sha256=sha256(data).hexdigest())
    if lead_cut:
        info.update(origins=[35257,28782],reduced_codes=[1872,2250])
    if early_cut:
        info.update(origins=[35257,28785],early_cut=True)
    if soft_left:
        info.update(torque_codes=[1872,2266],reduced_codes=[1888,2250],soft_left=True)
    (path/'manifest.json').write_text(json.dumps(info,indent=2)+'\n')
    return info


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__,allow_abbrev=False)
    p.add_argument('directory',type=Path)
    p.add_argument('--legs',action='store_true',help='select the supported rear leg bench')
    p.add_argument('--up32',action='store_true',help='select the 32-code supported bench profile')
    p.add_argument('--trim-left',action='store_true',help='reduce left retraction torque at the post-trip stand position')
    p.add_argument('--lead-cut',action='store_true',help='reduce torque after two matched polls with the same faster side')
    p.add_argument('--early-cut',action='store_true',help='also check for a widening speed gap across move and poll replies')
    p.add_argument('--soft-left',action='store_true',help='use the 32-code early-cut leg profile with a 2.40 Nm left start')
    p.add_argument('--powered',action='store_true',help='compile motion support for the selected bench')
    args=p.parse_args()
    print(compile_pair(args.directory.resolve(),args.powered,legs=args.legs,up32=args.up32,
                       trim_left=args.trim_left,lead_cut=args.lead_cut,early_cut=args.early_cut,
                       soft_left=args.soft_left))
