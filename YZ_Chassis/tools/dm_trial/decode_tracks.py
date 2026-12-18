"""Independently check the paired track SRAM trace without touching a probe."""
from pathlib import Path
from hashlib import sha256
import math
import json
import struct
import argparse
from statistics import pstdev
from decode import require, report, inspect_pose


def verify_gains(p, target, axis, polls, state, tx, tracking, edge_control=False):
    require(p[4:7]=='7ff' and p[-3:]=='7ff', 'velocity or feedforward')
    kp,kd=int(p[7:10],16),int(p[10:13],16)
    require(all(polls[j] and polls[j][-1][1]==1 and
                0<tx-polls[j][-1][0]<4000 for j in (5,6)), 'missing fresh pair')
    rx,_,pos,v=polls[axis][-1]
    require(rx>state['rx'], 'reused poll')
    state['rx']=rx
    err=target-pos
    require(-16<=err<=96 and 1994<=v<=2101, 'gain input range')
    interval=polls[axis][-3:]
    creeping=False
    if tracking and len(interval)==3 and all(row[1]==1 for row in interval):
        a,b,c=[row[2] for row in interval]
        creeping=(2051<=(v if axis==6 else 4095-v)<=2054 and
                  b-a in (0,1) and c-b in (0,1) and c>a)
    if edge_control:
        if target!=96 or pos not in (87,88):
            state['dip']=False
        elif pos==87 and len(interval)>1 and interval[-2][2]==88:
            state['dip']=True
    edge=(edge_control and pos==88 and state.get('dip',False) and state.get('extras',0)<2)
    eligible=(target==96 and (err>8 or edge) and pos-polls[11-axis][-1][2]<8 and
              (2045<=v<=2050 or creeping))
    state['quiet']=state['quiet']+1 if eligible else 0
    level=state['level']
    if state['quiet']==2:
        level=min(level+1,24)
        state['quiet']=0
    if err<0:
        level=0
    while True:
        k=327+82*level
        d=int(.1155*math.sqrt(k*500/4095)*819) if level else 491
        bound=k*47*(abs(err)+1)+d*18*(abs(v-2047)+1)+2443
        if not level or bound<=1150000:
            break
        level-=1
    require((kp,kd)==(k,d) and bound<=2200000, 'gain schedule or budget')
    if edge_control and level>state['level']:
        if edge:
            state['extras']=state.get('extras',0)+1
        state['dip']=False
        if (10<=err<=24 and polls[11-axis][-1][2]-pos>=4 and
                len(interval)==3 and pos-interval[1][2]==1 and
                interval[1][2]-interval[0][2] in (0,1) and state.get('catchup',0)<3):
            state['catchup']=state.get('catchup',0)+1
            state['quiet']=1
    if edge_control and level!=state['level']:
        state['last_change']=tx
    state['level']=level
    state['max_level']=max(state['max_level'],level)
    if level:
        state['max_boost_uNm']=max(state['max_boost_uNm'],bound)


def preflight_issue(events, origins, bracketed=False):
    """Identify the first failed read-only exchange, including valid CAN
    replies rejected by the firmware's stationary checks."""
    previous=0
    left=[origins[0]]
    spike=None
    for n,(axis,op,begin,tx,rx,lo,hi,a,b,valid) in enumerate(events[:66]):
        info=dict(event=n+1,axis=axis)
        if axis!=5+n%2 or op!=(2 if n<2 else 1):
            return dict(info,problem='sequence')
        if valid!=1 or not previous<=begin<=tx<rx<begin+1800:
            return dict(info,problem='exchange')
        previous=rx
        if op==2:
            if lo!=0x09330000+axis or a!=lo or hi or b:
                return dict(info,problem='RID9')
            continue
        if lo!=0xcc0000+axis or hi or a&255!=axis:
            return dict(info,problem='disabled_poll')
        pos=(a>>8&255)*256+(a>>16&255)
        speed=(a>>24)*16+(b>>4&15)
        torque=(b&15)*256+(b>>8&255)
        info.update(position=pos,delta=pos-origins[axis-5],speed_raw=speed,
                    speed_rad_s=round(speed*60/4095-30,6),torque_raw=torque)
        if not (0<(b>>16&255)<40 and 0<(b>>24)<40):
            return dict(info,problem='temperature',mos=b>>16&255,rotor=b>>24)
        if bracketed and axis==5:
            left.append(pos)
            if max(left)-min(left)>1 or (n==spike and pos!=left[-2]):
                return dict(info,problem='position')
        if not 2045<=speed<=2050:
            if (bracketed and axis==5 and spike is None and 4<=n<34
                    and speed in (2044,2051) and pos==left[-2]):
                spike=n+2
            else:
                return dict(info,problem='speed',allowed_raw=[2045,2050])
        if not 2028<=torque<=2067:
            return dict(info,problem='torque',allowed_raw=[2028,2067])
        if abs(info['delta'])>1:
            return dict(info,problem='position')
        if (n-2)%4==3 and rx-events[n-3][2]>=3000:
            return dict(info,problem='period')
    if len(events)<66:
        return dict(problem='incomplete',exchanges=len(events))
    return None


def idle_trace(data):
    """Check all four interleaved disabled streams before the short V5 test."""
    require(len(data)==65544 and struct.unpack_from('<II',data)==(4096,0),'idle trace header')
    rows={i:[] for i in range(5,9)}
    prev=0
    for n,(begin,rx,p) in enumerate(struct.iter_unpack('<II8s',data[8:])):
        i=5+n%4
        require(p[0]==i and prev<=begin<rx<begin+1800,'idle source, state or timing')
        require(not rows[i] or rx-rows[i][-1][0]<=4000,'idle gap')
        prev=rx
        rows[i].append((rx,int.from_bytes(p[1:3],'big'),(p[3]<<4)+(p[4]>>4)))
    result={}
    for axis,stream in rows.items():
        times,positions,speeds=zip(*stream)
        tol=3 if axis<7 else 10
        bad=[not 2048-tol<=v<=2047+tol for v in speeds]
        span=max(positions)-min(positions)
        # Use the same 5-only exception density as the 32-poll check.
        # The subsequent short check also verifies the adjacent positions.
        ok=(span<=int(axis==5) and not any(bad[-16:]) and
            sum(bad)<=(len(stream)//32 if axis==5 else 0) and
            min(speeds)>=2048-tol-int(axis==5) and max(speeds)<=2047+tol+int(axis==5))
        result[axis]=dict(position_range=[min(positions),max(positions)],
                          net_codes=positions[-1]-positions[0],speed_range=[min(speeds),max(speeds)],
                          speed_std_rad_s=pstdev(speeds)*(60 if axis<7 else 20)/4095,
                          position_span_deg=math.degrees(25*span/65535),
                          outliers=sum(bad),last16_outliers=sum(bad[-16:]),samples=len(stream),
                          duration_us=times[-1]-times[0],passed=ok)
    return result


def idle_check(folder):
    image=(folder/'ram.bin').read_bytes()
    require(sha256(image).hexdigest()=='9db42f334f8ba75b3f46aa32ca36f5a79a0d89712d75ca37959e0149e446d78a'
            and image==(folder/'readback.bin').read_bytes(),'unexpected passive image')
    axes=idle_trace((folder/'trace.bin').read_bytes())
    check=inspect_pose((folder/'report.bin').read_bytes())
    unstable=[s['id'] for s in check['summary'] if not s['stable']]
    return dict(axes=axes,unstable_at_start=unstable,timeout_raw=check['timeout_raw'],
                passed=not unstable and check['timeout_raw']==[0]*4 and
                all(row['passed'] for row in axes.values()),motion_permitted=False)


def angle_samples(blob):
    """Parse the interleaved ID 5/6 diagnostic capture, not an enable check."""
    require(len(blob)==49156 and struct.unpack_from('<I',blob)==(4096,), 'angle trace header')
    keys=(30,31,32,33,34,35,36,37,55,56,59,60,61,62,80,81)
    values={i:{80:[],81:[]} for i in (5,6)}
    prev=0
    for n,(us,req,raw) in enumerate(struct.iter_unpack('<II4s',blob[4:])):
        axis=5+n%2
        reg=keys[(n//2)%16] if n<64 else 80+n//2%2
        require(req==(reg<<24 | 0x330000 | axis) and us>prev and
                (not prev or us-prev<1800),'angle register order or timestamp')
        prev=us
        if reg in (80,81):
            value,=struct.unpack('<f',raw)
            require(math.isfinite(value),'invalid angle')
            values[axis][reg].append(value)
    return {i:{key:dict(count=len(samples),std_urad=1e6*pstdev(samples),
                         span_urad=1e6*(max(samples)-min(samples)))
               for key,samples in regs.items()} for i,regs in values.items()}


def angle_diagnostic(folder):
    image=(folder/'ram.bin').read_bytes()
    require(sha256(image).hexdigest()=='86eab8dd9196572266590514774077d7344cf020d0ebbfa9b9d9b3fc93438b37'
            and image==(folder/'readback.bin').read_bytes(),'unexpected angle image')
    check=inspect_pose((folder/'report.bin').read_bytes())
    return dict(angles=angle_samples((folder/'trace.bin').read_bytes()),
                unstable_at_start=[s['id'] for s in check['summary'] if not s['stable']],
                timeout_raw=check['timeout_raw'],motion_permitted=False)


def decode(folder):
    m=json.loads((folder/'manifest.json').read_text())
    image=(folder/'ram.bin').read_bytes()
    require(sha256(image).hexdigest()==m['sha256'] and image==(folder/'readback.bin').read_bytes(),
            'image or readback mismatch')
    check=report((folder/'report.bin').read_bytes())
    require(check['timeout_raw']==[0]*4, 'initial watchdog configuration changed')
    data=(folder/'pair.bin').read_bytes()
    magic,n,reason,left,right,changed,attempted,neutral,off,still,restored,start,stop,peak,goal,cycles=struct.unpack_from('<16I',data)
    require(magic==0x54503536 and n<=768 and len(data)==30784,'trace header')
    result=dict(powered=m['powered'],reason=reason,events=n,attempted=attempted,neutral=neutral,
                disabled=off,still=still,changed=changed,restored=restored,peak_skew_codes=peak,
                enabled_window_us=stop-start if start else 0,goal_samples=goal,cycles=cycles,
                passed=False,motion_permitted=False)
    events=list(struct.iter_unpack('<10I',data[64:64+40*n]))
    require(m.get('preflight') in (None,'bracketed_5'),'unknown preflight policy')
    issue=preflight_issue(events,(left,right),m.get('preflight')=='bracketed_5')
    if issue:
        result['preflight_issue']=issue
    if not events:
        return result
    sets={i:[] for i in (5,6)}
    polls={i:[] for i in (5,6)}
    moves={i:[] for i in (5,6)}
    policy=m.get('policy')
    require(policy in (None,'individual_v2','terminal_v3','tracking_v4','tracking_v5'), 'unknown track policy')
    scheduled=policy in ('terminal_v3','tracking_v4','tracking_v5')
    gains={i:dict(rx=0,quiet=0,level=0,max_level=0,max_boost_uNm=0) for i in (5,6)}
    seen={i:[] for i in (5,6)}
    prev=0
    clean=issue is None
    for i,op,begin,tx,rx,lo,hi,a,b,valid in events:
        require(i in seen and 1<=op<=7, 'unexpected axis or opcode')
        if not valid or not prev<=begin<=tx<rx<begin+1800:
            clean=False
            continue
        prev=rx
        seen[i].append(op)
        if op in (2,3):
            require(lo==a==(i|(0x09330000 if op==2 else 0x09550000)) and
                    (hi==0 if op==2 else hi==b), 'RID mismatch')
            sets[i].append((op,b))
            continue
        require(a&15==i, 'source mismatch')
        status=a>>4&15
        pos=((a>>8)&255)*256+((a>>16)&255)
        speed=(a>>24)*16+(b>>4&15)
        delta=(pos-(left if i==5 else right))*(-1 if i==5 else 1)
        if op==1:
            require(lo==0xcc0000+i and hi==0,'poll')
            polls[i].append((rx,status,delta,speed))
        elif op in (4,7):
            require(lo==0xffffffff and hi==(0xfcffffff if op==4 else 0xfdffffff) and
                    status==int(op==4),'FC/FD')
        elif op==5:
            p=struct.pack('<II',lo,hi).hex()
            target=(int(p[:4],16)-(left if i==5 else right))*(-1 if i==5 else 1)
            if scheduled:
                verify_gains(p,target,i,polls,gains[i],tx,policy!='terminal_v3',policy=='tracking_v5')
            else:
                require(p[4:]=='7ff1471eb7ff', 'fixed gains')
            require(status==1 and 0<target<=96 and
                    start<=tx<stop and tx-start<360000, 'command payload or time')
            moves[i].append(target)
        elif op==6:
            require((lo>>16)==0xf07f and hi==0xff070000 and status==1,'neutralization')
    if not m['powered']:
        if policy=='tracking_v5':
            result['idle']=idle_check(folder.parent/'idle')
            clean &= result['idle']['passed']
            for axis,origin in ((5,left),(6,right)):
                low,high=result['idle']['axes'][axis]['position_range']
                clean &= max(high,origin)-min(low,origin)<=int(axis==5)
        result['passed']=bool(clean and reason==8 and n==66 and not (changed|attempted|neutral|off|restored)
            and all(seen[i]==[2]+[1]*32 and sets[i]==[(2,0)] and
                    all(st==0 and abs(dp)<=1 for _,st,dp,v in polls[i]) for i in seen))
        result['speed_exceptions']=[dict(axis=i,poll=k+1,raw=v) for i in seen
            for k,(_,_,_,v) in enumerate(polls[i]) if not 2045<=v<=2050]
        if result['passed']:
            result['longest_cycle_us']=max(events[k+3][4]-events[k][2] for k in range(2,n,4))
            require(result['longest_cycle_us']<3000,'period overrun')
        return result
    result['final_codes']={}
    for i in seen:
        tail=polls[i][-16:]
        if off==3 and still==16:
            last_fd=max(e[3] for e in events if e[1]==7 and e[9])
            require(len(tail)==16 and all(t>last_fd and not st and 2045<=v<=2050 for t,st,_,v in tail)
                    and max(x[2] for x in tail)-min(x[2] for x in tail)<=1,'stop confirmation')
            result['final_codes'][i]=tail[-1][2]*(-1 if i==5 else 1)
    result['final_deg']={i:round(x*math.degrees(25/65535),4) for i,x in result['final_codes'].items()}
    refs_ok=all(len(seq)==cycles and seq[-1:]==[96] and
                all(b-a in (0,4) for a,b in zip([0]+seq,seq)) for seq in moves.values())
    if scheduled:
        result['gain_peaks']={i:{k:gains[i][k] for k in ('max_level','max_boost_uNm')} for i in seen}
    if policy=='tracking_v5':
        result['edge_steps']={i:gains[i].get('extras',0) for i in seen}
        result['catchup_samples']={i:gains[i].get('catchup',0) for i in seen}
    if policy is not None:
        refs_ok &= all(abs(a-b)<=32 for a,b in zip(moves[5],moves[6]))
    else:
        refs_ok &= moves[5]==moves[6]
    result['last_targets']={i:seq[-1] if seq else None for i,seq in moves.items()}
    result['terminal']={}
    for i in seen:
        active=[(rx,dp,v) for rx,st,dp,v in polls[i] if st==1 and start<rx<stop]
        if not active:
            refs_ok=False
            continue
        last=active[-1][1]
        at=active[-1][0]
        for rx,dp,_ in reversed(active):
            if abs(dp-last)>1:
                break
            at=rx
        result['terminal'][i]=dict(forward_codes=last,remaining_codes=96-last,
                                    within_one_code_us=active[-1][0]-at)
        refs_ok &= len(active)>=16 and all(abs(dp-96)<=8 and 2045<=v<=2050
                                            for _,dp,v in active[-16:])
        if policy=='tracking_v5' and len(active)>=16:
            refs_ok &= active[-16][0]>gains[i].get('last_change',0)
        refs_ok &= all(0<b[0]-a[0]<=4000 for a,b in zip(active,active[1:]))
    result['passed']=bool(clean and reason==7 and start<stop<=start+360000 and peak<32 and goal==16 and
         changed==attempted==neutral==off==restored==3 and still==16 and
         refs_ok and
         all(sets[i]==[(2,0),(3,400),(2,400),(3,0),(2,0)] and
             all(seen[i].count(k)==1 for k in (4,6,7)) for i in seen))
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('folder',type=Path)
    modes=p.add_mutually_exclusive_group()
    modes.add_argument('--idle-only',action='store_true',help='check a 4096-frame disabled capture')
    modes.add_argument('--angles',action='store_true',help='inspect paired register 80/81 readings')
    args=p.parse_args()
    if args.angles:
        print(json.dumps(angle_diagnostic(args.folder),indent=2))
        raise SystemExit(0)
    r=idle_check(args.folder) if args.idle_only else decode(args.folder)
    print(json.dumps(r,indent=2))
    raise SystemExit(0 if r['passed'] else 1)
