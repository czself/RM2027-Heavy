"""Rebuild the 2834 chassis references from the archived, disabled CAN replies."""
import argparse
from hashlib import sha256
import json
import math
from pathlib import Path
from statistics import median
import struct
import sys

from evidence import TOOLS, raw, require, readback
from supported import passive, unpack

sys.path.insert(0, str(TOOLS / 'dm_id'))
import dm_pose


def verified(folder, name):
    data = raw(folder / name)
    entries = (line.split('  ', 1) for line in (folder / 'SHA256SUMS').read_text().splitlines())
    expected = {key.removeprefix('./'): digest for digest, key in entries}
    require(sha256(data).hexdigest() == expected[name], f'记录摘要不符 {name}')
    return data


def tracks(folder):
    # Operator identified right -> reverse as the lower runs moving rearward.
    codes = []
    for capture in ('right', 'reverse', 'back'):
        readback(folder / capture)
        data = verified(folder, capture + '/report.bin')
        require(len(data) == 3132, '履带姿态记录长度不符')
        rows = dm_pose.decode(data[-4*dm_pose.WORDS:])['pose']
        require(all(r['valid']==7 and r['source']==r['id'] and r['status']==0 for r in rows),
                '履带采样缺失或使能')
        codes.append([median(int(r['raw'][2:6],16) for r in rows[i::4]) for i in (0,1)])
    result = {}
    for axis,(a,b,c) in enumerate(zip(*codes),5):
        require((b-a)*(c-b)<0 and max(abs(b-a),abs(c-b))<32768, '方向未反转或疑似跨周')
        sign = 1 if b>a else -1
        result[axis] = dict(rearward_codes=b-a,forward_codes=c-b,
                            lower_run_rearward_sign=sign,installation_sign=-sign)
    return result


def leg_reference(axis, ground, hanging):
    require(len(ground)==len(hanging)==2 and len(set(ground))==len(set(hanging))==1,
            '两次测量姿态不一致')
    a,b = ground[0],hanging[0]
    require(a==dm_pose.GROUND_REPEAT[axis] and b==dm_pose.HANGING_REPEAT[axis]
            and 0<abs(b-a)<32768, '不符合本车基准，请重新核对安装和编码器')
    ref = dm_pose.relative_leg(axis,b)
    return dict(ground_code=a,hanging_code=b,ground_encoder_rad=(a/65535-.5)*25,
                extension_sign=1 if b>a else -1,span_codes=abs(b-a),
                observed_span_deg=ref['observed_span_deg'],absolute_zero_rad=None,
                soft_limits_rad=None)


def hanging_ruler(ref, rear_mm, division_mm=None):
    """AB below A. A positive reading places B aft of A in chassis coordinates."""
    arm = 99.0  # yz_geometry.c, AB (mm)
    require(math.isfinite(rear_mm) and abs(rear_mm) < arm and
            (division_mm is None or (math.isfinite(division_mm) and
             0 < division_mm < arm-abs(rear_mm))),
            '读数或刻度无效。需要沿车架纵向的投影，不能使用 AB 斜长')
    sign = -ref['extension_sign']
    step = 25/65535
    p = (ref['hanging_code']/65535-.5)*25
    def crank(x):
        return -math.acos(-x/arm)
    q = crank(rear_mm)
    zero = p-sign*q
    ground = sign*(ref['ground_encoder_rad']-zero)
    require(-math.pi < ground < 0, '估算收回角不在短臂朝下的分支，请核对方向和测量姿态')
    # Two independently rounded readings of the same ruler. Their errors
    # can add to one division. This excludes parallax and manufacturing error.
    interval = rounding = None
    if division_mm is not None:
        endpoints = [crank(rear_mm+division_mm),crank(rear_mm-division_mm)]
        bounds = sorted(p-sign*v for v in endpoints)
        interval = [bounds[0]-step/2,bounds[1]+step/2]
        rounding = math.degrees(max(abs(q-x) for x in endpoints)+step/2)
    return dict(rear_mm=rear_mm,division_mm=division_mm,nominal_arm_mm=arm,
                reference_code=ref['hanging_code'],motor_sign=sign,
                hanging_estimate_deg=math.degrees(q),ground_estimate_deg=math.degrees(ground),
                zero_estimate_rad=zero,zero_rounding_interval_rad=interval,
                rounding_only_max_deg=rounding,
                zero_verified=False,motion_permitted=False)


def calibrate(root):
    captures = (('20261218-ground.8tM4mVBt','ground'),('20261218-check-addY7I','sample'),
                ('20261218-hanging-xcQgMNuP','sample'),('20261218-four-ThJt3dVR','sample'))
    records = []
    saved = None
    axes = {i:[] for i in range(5,9)}
    for name,part in captures:
        folder = root / name
        trace = verified(folder, part+'/trace.bin')
        regs = verified(folder, part+'/regs.bin')
        require(len(regs)==1028 and struct.unpack_from('<I',regs)==(128,) and
                regs[4:516]==regs[516:] and (saved is None or saved==regs),'寄存器变化')
        saved = regs
        snap = passive(folder/part, bare_20261218=True)
        records.append(dict(folder=name,sha256=snap['trace_sha256'],
                            pair=snap['paired_idle']['bare_20261218']))
        for _,_,data in struct.iter_unpack('<II8s',trace[8:]):
            axis = data[0]
            axes[axis].append(unpack(axis,data.hex())[1:])
    raw_regs = dict(struct.iter_unpack('<II',saved[4:516]))
    require(len(raw_regs)==64,'重复寄存器')
    motors = tracks(root/'20261217-180202-tracks.xPPIIIrC')
    for axis,rows in axes.items():
        pos,v,t = zip(*rows)
        require(len(pos)==4096 and raw_regs[0x09330000+axis]==0,'条数或超时寄存器变化')
        if axis>=7:
            groups = [pos[k:k+1024] for k in range(0,4096,1024)]
            require(all(min(g)==max(g) for g in groups) and max(map(abs,v))<.05,
                    '后腿位置或速度不稳定')
            codes = [g[0] for g in groups]
            motors[axis] = leg_reference(axis,codes[:2],codes[2:])
        motors[axis].update(samples=len(pos),speed_over_count=sum(abs(x)>=.05 for x in v),
            disabled_peak_speed_rad_s=max(map(abs,v)),disabled_peak_feedback_nm=max(map(abs,t)),
            timeout_raw=raw_regs[0x09330000+axis],verified_drive_limits=None)
    return dict(board_suffix='2834',bus=1,scope='bare_chassis_no_rear_gas_springs',
                source=records,motors=motors,deg_per_code=math.degrees(25/65535),
                motion_permitted=False,active_stop_verified=False)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('archive',type=Path)
    parser.add_argument('--hanging-ruler',type=float,nargs='+',metavar='MM',
                        help='12 月 18 日下垂姿态，依次传左、右投影和可选的最小刻度，B 在 A 后方为正')
    args=parser.parse_args()
    if args.hanging_ruler and len(args.hanging_ruler) not in (2,3):
        parser.error('--hanging-ruler 需要左、右投影和可选的最小刻度，单位均为毫米')
    try:
        result=calibrate(args.archive)
        if args.hanging_ruler:
            left,right,*scale=args.hanging_ruler
            division=scale[0] if scale else None
            result['ruler_estimates']={i:hanging_ruler(result['motors'][i],mm,division)
                                       for i,mm in ((7,left),(8,right))}
        print(json.dumps(result,indent=2,allow_nan=False))
    except (ValueError,OSError) as exc:
        parser.error(str(exc))
