"""离线复核 7、8 号短测。将行程差保护退出与到位、到时分开记录。"""
import argparse
import json
from pathlib import Path
import struct
from hashlib import sha256

from evidence import doc, raw, readback, require
from supported import passive, paired, unpack
from leg_stops import DEG, measure
from dm_trial.decode import report


BARE_SCOPE='bare_chassis_no_rear_gas_springs'


def bench_scope(info):
    # 历史短测配置按无气弹簧底盘编译。配置范围不能代替现场装配信息。
    scope=info.get('profile_scope',BARE_SCOPE)
    require(scope==BARE_SCOPE,'装簧配置不能套用无簧短测参数')
    return scope


def lead_windows(events, start, fd, origins):
    """仅作事后诊断。两侧同轮查询都回齐后，再比较下一对给定前的行程。"""
    windows=[]
    for k in range(46,fd-2,4):
        a,b=events[k:k+2]
        require(a[:2]==(7,1) and b[:2]==(8,1) and events[k+2][:2]==(7,5),
                '行程比较需要同轮的两侧查询')
        gap=b[4]-a[4]
        if not 0<gap<=850:
            continue
        pos=[unpack(row[0],struct.pack('<II',row[7],row[8]).hex())[1] for row in (a,b)]
        dl,dr=origins[0]-pos[0],pos[1]-origins[1]
        windows.append(dict(rx_us=b[4]-start,gap_us=gap,left=dl,right=dr,diff=dl-dr))
    # 单个位置码可能处在量化边界。保留先前同向领先的证据，不改变控制阈值。
    first=next((dict(**b,leading=7 if b['diff']>0 else 8)
                for a,b in zip(windows,windows[1:])
                if b['rx_us']-a['rx_us']<=4000 and a['diff']*b['diff']>0 and abs(b['diff'])>=2),None)
    return dict(windows=windows,first_repeated_lead=first)


def cuts(events,fd,origins,*,early=False):
    """Predict a reduction from completed query pairs, independent of transmitted torque fields."""
    result={}
    previous=None
    def compare(pair,op):
        require([e[:2] for e in pair]==[(7,op),(8,op)],'缺少配对反馈')
        diff=0
        speeds=[]
        for j,e in enumerate(pair):
            raw=struct.pack('<II',e[7],e[8])
            diff+=origins[j]-int.from_bytes(raw[1:3],'big')
            v=raw[3]*16+(raw[4]>>4)
            speeds.append(v if j else 4095-v)
        gap=pair[1][4]-pair[0][4]
        leader=None
        if 0<gap<=850 and abs(diff)<4:
            if diff>=0 and speeds[0]-speeds[1]>=9:
                leader=7
            if diff<=0 and speeds[1]-speeds[0]>=9:
                leader=8
        return leader,abs(speeds[0]-speeds[1])

    for k in range(46,fd-2,4):
        leader,gap=compare(events[k:k+2],1)
        confirmed=leader==previous
        if early and k>=50:
            candidate,first_gap=compare(events[k-2:k],5)
            separation=events[k+1][4]-events[k-1][4]
            confirmed |= candidate==leader and gap>first_gap and 500<=separation<=1800
        if leader and confirmed:
            index=k+2+(leader-7)
            if index<fd:
                result.setdefault(leader,index)
        previous=leader
    return result


def pulse(data, *, up32=False, trim_left=False, lead_cut=False,early_cut=False,soft_left=False):
    require(len(data)==20544, '记录长度错误')
    magic,n,reason,left,right,changed,on,off,still,restored,start,stop,peak,m7,m8,fault = (
        struct.unpack_from('<16I',data))
    require(not trim_left or up32, '减力试验需使用 32 码配置')
    require(not lead_cut or trim_left, '动态减力试验配置错误')
    require(not early_cut or lead_cut, '提前减力试验配置错误')
    require(not soft_left or early_cut, '左腿低起步力矩配置错误')
    q8,limit,window=(28761 if trim_left else 28759,32,54000) if up32 else (28754,8,27000)
    if lead_cut:
        q8=28785 if early_cut else 28782
    torque_codes=(1872 if soft_left else 1856 if trim_left else 1829,2266)
    require(magic==0x4c503738 and 82<=n<=512 and reason in (8,9,10)
            and (changed,on,off,still,restored,fault)==(3,3,3,16,3,0)
            and (left,right)==(35257,q8) and 0<stop-start<=window,
            '双腿短测未完整收尾或起点不符')
    events=list(struct.iter_unpack('<10I',data[64:64+40*n]))
    seq=[(i,op) for i,op,*_ in events]
    legs=(7,8)
    init=[(i,2) for i in legs]+[(7,1),(8,1)]*16
    for ops in ((3,2),(1,6),(4,6),(1,)):
        init.extend((i,op) for i in legs for op in ops)
    require(seq[:len(init)]==init and seq.count((7,7))==seq.count((8,7))==1,'初始化或失能次数不符')
    fd=seq.index((7,7))
    drive=seq[len(init):fd]
    polls=seq[fd+2:-4]
    require(0<len(drive)<=4*(window//3000) and drive==([(7,5),(8,5),(7,1),(8,1)]*(window//3000))[:len(drive)]
            and (m7,m8)==(drive.count((7,5)),drive.count((8,5))) and m8>0
            and seq[fd:fd+2]==[(7,7),(8,7)] and len(polls)>=32
            and polls==[(7,1),(8,1)]*(len(polls)//2)
            and seq[-4:]==[(7,3),(7,2),(8,3),(8,2)],'试验顺序、查询或恢复不符')
    require(events[41][4]<=start<=events[42][2] and events[fd-1][4]<=stop<=events[fd][2],
            '起止时间不符')
    samples={7:[],8:[]}
    reduction=cuts(events,fd,(left,right),early=early_cut) if lead_cut else {}
    active=[]
    high={7:0,8:0}
    distance={7:0,8:0}
    stamp={}
    previous=skew=0
    for k,(i,op,submit,tx,rx,lo,hi,a,b,valid) in enumerate(events):
        require(valid==1 and previous<submit<tx<rx and rx-submit<1800,'事务失序、失败或超时')
        previous=rx
        if op in (2,3):
            value=400 if 34<=k<38 else 0
            require(lo==a==((0x09330000 if op==2 else 0x09550000)|i) and
                    hi==(value if op==3 else 0) and b==value, 'RID 9 写入或读回不符')
            continue
        origin=left if i==7 else right
        if op==1:
            require((lo,hi)==(0xcc0000+i,0),'查询目标错误')
        elif op in (4,7):
            require(lo==0xffffffff and hi==(0xfcffffff if op==4 else 0xfdffffff),'使失能帧错误')
        else:
            code=torque_codes[i-7] if op==5 else 2047+int(i==8)
            if op==5 and i in reduction and k>=reduction[i]:
                code=(1888 if soft_left else 1872,2250)[i-7]
            require(struct.pack('<II',lo,hi)==struct.pack('>HIH',origin,0x7ff00000,code),
                    '力矩、增益或位置字段错误')
        word=struct.pack('<II',a,b)
        status,pos,v,t=unpack(i,word.hex())
        delta=(pos-origin)*(-1 if i==7 else 1)
        require(status==int(42<=k<fd) and 0<min(word[6:])<=max(word[6:])<40,
                '状态或温度错误')
        if k<len(init):
            require(delta==0 and abs(v)<.05 and abs(t)<.1,'给定前已偏离静止起点')
            continue
        series=samples[i]
        if series:
            require(rx-series[-1][0]<=4000,'同轴反馈间隔过大')
        series.append((rx,delta,v,t))
        if k<fd:
            active.append(dict(id=i,us=rx,raw=word.hex()))
            distance[i]=delta
            stamp[i]=rx
            high[i]=max(high[i],delta)
            skew=max(skew,abs(distance[7]-distance[8]))
            require(0<=delta and high[i]-delta<2 and (skew<4 or (reason==8 and k==fd-1))
                    and abs(v)<.6 and abs(t)<4
                    and rx<start+window and (delta<limit or k==fd-1),'带电阶段越界')
    expected=8 if skew>=4 else 10 if max(high.values())>=limit else 9
    require(peak==skew and reason==expected,'退出原因或行程差不符')
    result={}
    for i,rows in samples.items():
        tail=rows[-16:]
        require(max(r[1] for r in tail)-min(r[1] for r in tail)<=1 and
                all(abs(r[2])<.05 and abs(r[3])<.1 for r in tail),'未连续停稳')
        final=rows[-1][1]
        maximum=max(r[1] for r in rows)
        result[i]=dict(peak_up_deg=maximum*DEG,net_up_deg=final*DEG,
                       drop_to_final_deg=(maximum-final)*DEG,
                       peak_enabled_codes=high[i],final_code=(left-final if i==7 else right+final))
    return dict(axes=result,reason={8:'skew_trip',9:'time',10:'travel'}[reason],
                speed_comparison=compare_speeds(events[len(init):fd]),
                reduction_tx_us={i:events[k][3]-start for i,k in reduction.items()},
                before_commands=lead_windows(events,start,fd,(left,right)),
                target_reached=reason==10,requested_stop_us=stop-start,
                last_enabled={i:dict(codes=distance[i],rx_us=stamp[i]-start) for i in legs},
                last_rx_gap_us=abs(stamp[7]-stamp[8]),
                fd_tx_gap_us=events[fd+1][3]-events[fd][3],fd_ack_us=events[fd+1][4]-start,
                observed_skew_codes=peak,aligned_enabled_skew_deg=paired(active)['max_delta_difference_deg'],
                stroke_verified=False,active_estop_verified=False,motion_permitted=False)


def review(root):
    folder=root/'up'
    readback(folder)
    require(sha256(raw(folder/'ram.bin')).hexdigest()==doc(folder/'manifest.json')['sha256'],
            '镜像不符')
    require(report(raw(folder/'report.bin'))['timeout_raw']==[0]*4,'启用前超时不符')
    before,after=[passive(root/p)['axes'] for p in ('static01','final_read')]
    info=doc(folder/'manifest.json')
    scope=bench_scope(info)
    wide=info['target_codes']==32
    codes=info.get('torque_codes',[1829,2266])
    soft=info.get('soft_left',False)
    require(type(soft) is bool and (not soft or info.get('early_cut') is True),'左腿起步标记错误')
    trim=codes==[1872 if soft else 1856,2266]
    lead='reduced_codes' in info
    if lead:
        require(info['reduced_codes']==[1888 if soft else 1872,2250] and trim, '动态减力码错误')
    early=info.get('early_cut',False)
    require(type(early) is bool and (not early or lead),'提前减力标记错误')
    q8=28785 if early else 28782 if lead else 28761 if trim else 28759
    require((trim or codes==[1829,2266]) and (info['duration_us'],info['target_codes'],info['origins'])==
            ((54000,32,[35257,q8]) if wide else (27000,8,[35257,28754])),
            '双腿试验配置不符')
    result=pulse(raw(folder/'log.bin'),up32=wide,trim_left=trim,lead_cut=lead,early_cut=early,
                 soft_left=soft)
    result['profile_scope']=scope
    for i,p in enumerate(info['origins'],7):
        require(before[i]['codes']==[p,p] and after[i]['codes']==[result['axes'][i]['final_code']]*2,
                '独立复读与短测不符')
    require(raw(root/'static01/regs.bin')==raw(root/'final_read/regs.bin') and
            raw(root/'before.bin')==raw(root/'after.bin')==raw(root/'manual.bin'),'寄存器或原固件变化')
    return result


def response_at(rows, elapsed):
    """Interpolate enabled samples only, relative to this axis's first torque TXOK."""
    for (a,v,t),(b,w,u) in zip(rows,rows[1:]):
        if a<=elapsed<=b:
            require(0<b-a<=4000,'跨越反馈缺口')
            weight=(elapsed-a)/(b-a)
            return dict(speed_rad_s=v+weight*(w-v),feedback_nm=t+weight*(u-t),
                        bracket_us=[a,b])
    return None


def compare_speeds(drive):
    """对齐各轴第一条力矩帧的 TXOK，仅统计两侧使能期间的反馈。"""
    rows={7:[],8:[]}
    first={}
    for axis,op,_,tx,rx,_,_,lo,hi,valid in drive:
        require(axis in rows and valid==1 and op in (1,5) and tx<rx,'双腿动作记录异常')
        if axis not in first:
            require(op==5,'缺少起步给定')
            first[axis]=tx
        status,_,v,t=unpack(axis,struct.pack('<II',lo,hi).hex())
        require(status==1,'不能用失能帧比较速度')
        sign=-1 if axis==7 else 1
        rows[axis].append((rx-first[axis],v*sign,t*sign))
    require(len(first)==2,'缺少另一侧起步给定')
    matched=[]
    for us in (8000,12000,16000,20000,23000,30000,40000,50000):
        left,right=(response_at(rows[i],us) for i in (7,8))
        if left and right:
            matched.append(dict(elapsed_us=us,left=left,right=right,
                                speed_gap_rad_s=left['speed_rad_s']-right['speed_rad_s']))
    return dict(right_tx_delay_us=first[8]-first[7],by_first_torque_tx=matched)


def compare_right(pair_root,single_root):
    """Compare the same right starting code and command without extrapolating beyond FD."""
    result=review(pair_root)
    pair=raw(pair_root/'up/log.bin')
    header=struct.unpack_from('<16I',pair)
    folder=single_root/'up8'
    readback(folder)
    require(bench_scope(doc(folder/'manifest.json'))==result['profile_scope'],'试验配置不同')
    single=raw(folder/'pulse.bin')
    h=struct.unpack_from('<32I',single)
    stop=measure(single)
    require(h[1:5]==(8,2266,27000,2) and h[10:12]==header[3:5] and
            1<=h[7]<=9 and h[16] in (1,2) and h[22]-h[12]<=27000 and
            stop['still_confirmed'] and not any(h[29:]),'单测起点、指令或收尾不符')
    require(sha256(raw(folder/'ram.bin')).hexdigest()==doc(folder/'manifest.json')['sha256']
            and raw(single_root/'before.bin')==raw(single_root/'after.bin')==raw(single_root/'manual.bin')
            and raw(single_root/'static01/regs.bin')==raw(single_root/'final_read/regs.bin')
            ==raw(pair_root/'static01/regs.bin'),'单测镜像或参数不符')
    before,after=[passive(single_root/p)['axes'] for p in ('static01','final_read')]
    require(before[7]['codes']==after[7]['codes']==[h[10]]*2 and before[8]['codes']==[h[11]]*2,
            '左腿位置或右腿起点变化')
    events=list(struct.iter_unpack('<10I',single[128:128+h[5]*40]))
    end=unpack(8,struct.pack('<II',*events[-3][6:8]).hex())[1]
    require(after[8]['codes']==[end]*2,'右腿停稳后位置不符')
    def enabled(items):
        rows=[]
        for tx,rx,lo,hi in items:
            if not rows:
                first=tx
            status,_,v,t=unpack(8,struct.pack('<II',lo,hi).hex())
            if not status:
                break
            require(status==1,'右腿状态异常')
            rows.append((rx-first,v,t))
        return rows
    one=enabled((e[2],e[3],e[6],e[7]) for e in events[8:])
    both=enabled((e[3],e[4],e[7],e[8]) for e in
                 struct.iter_unpack('<10I',pair[64+48*40:64+header[1]*40]) if e[0]==8)
    require(8 not in result['reduction_tx_us'],'右腿给定发生改变，不能直接比较')
    comparisons=[]
    for us in (8000,12000,16000,20000,23000):
        a,b=response_at(one,us),response_at(both,us)
        if a and b:
            comparisons.append(dict(elapsed_us=us,single=a,pair=b))
    require(comparisons,'没有共同采样区间')
    return dict(profile_scope=result['profile_scope'],origin=h[11],final_code=end,active_us=stop['active_us'],
                by_first_torque_tx=comparisons,motion_permitted=False)


if __name__=='__main__':
    args=argparse.ArgumentParser(description=__doc__)
    args.add_argument('folder',type=Path)
    args.add_argument('--single-right',type=Path,help='同起点的右腿单测记录目录')
    options=args.parse_args()
    result=compare_right(options.folder,options.single_right) if options.single_right else review(options.folder)
    print(json.dumps(result,indent=2,allow_nan=False))
