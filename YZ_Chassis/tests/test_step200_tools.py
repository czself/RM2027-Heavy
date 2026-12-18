"""Offline binary-format and input-boundary fixtures. Never opens a probe."""
from pathlib import Path
import struct
import json
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest

TOOLS = Path(__file__).resolve().parents[1]/'tools'
sys.path[:0] = [str(TOOLS/'step200'), str(TOOLS)]
import decode_log as log
import decode_axis as ax
import supported
import leg_stops
import leg_pair_review
from dm_trial.decode import pair_stop
import static_calibration
import keyboard as kb

CHECK = Path(sys.argv.pop(1)).resolve()


class Tools(unittest.TestCase):
    def test_bench_scope(self):
        self.assertEqual(leg_pair_review.bench_scope({}),'bare_chassis_no_rear_gas_springs')
        with self.assertRaises(ValueError):
            leg_pair_review.bench_scope({'profile_scope':'rear_gas_springs_installed'})

    def test_pair_speed_alignment(self):
        def event(axis,elapsed,speed):
            start=1000 if axis==7 else 1500
            raw=struct.pack('>BHHBBB',axis+16,32000,speed<<4,0,21,21)
            a,b=struct.unpack('<II',raw)
            return axis,5,0,start+elapsed,start+elapsed+300,0,0,a,b,1
        drive=[event(i,t,4095-v if i==7 else v)
               for t,v in ((0,2050),(3000,2051),(6000,2060),(9000,2070)) for i in (7,8)]
        result=leg_pair_review.compare_speeds(drive)
        self.assertEqual(result['right_tx_delay_us'],500)
        samples=result['by_first_torque_tx']
        self.assertEqual(len(samples),1)
        self.assertAlmostEqual(samples[0]['speed_gap_rad_s'],0)
        self.assertEqual(leg_pair_review.compare_speeds(drive[:-1])['by_first_torque_tx'],[])

    def test_response_time_brackets(self):
        rows=[(200,0.1,1.0),(2200,0.2,2.0),(6300,0.3,3.0)]
        at=leg_pair_review.response_at
        self.assertIsNone(at(rows,199))
        self.assertIsNone(at(rows,6301))
        self.assertAlmostEqual(at(rows,1200)['speed_rad_s'],0.15)
        self.assertEqual(at(rows,2200)['feedback_nm'],2.0)
        with self.assertRaises(ValueError):
            at(rows,3000)

    def test_lead_windows(self):
        def window(us, a, b, gap=300):
            def reply(axis,t,p):
                lo,hi=struct.unpack('<II',bytes.fromhex(f'{axis+16:02x}{p:04x}7ff8001514'))
                return axis,1,0,0,t,0,0,lo,hi,1
            return [reply(7,us,35257-a),reply(8,us+gap,28759+b),(7,5),(8,5)]
        def candidate(*blocks):
            rows=[None]*46+sum(blocks,[])
            return leg_pair_review.lead_windows(rows,0,len(rows),(35257,28759))['first_repeated_lead']
        a=window(1000,2,1)
        self.assertIsNone(candidate(a,window(4000,3,2)))
        self.assertIsNone(candidate(a,window(4000,4,2,1711)))
        self.assertIsNone(candidate(a,window(4000,2,4)))
        self.assertIsNone(candidate(a,window(7000,4,2)))
        self.assertEqual(candidate(a,window(4000,3,1))['leading'],7)
        self.assertEqual(candidate(window(1000,1,2),window(4000,2,4))['leading'],8)

    def test_reduction_timing(self):
        origins=(35257,28785)
        def pair(op,us,dv,offset=350):
            rows=[]
            for side in range(2):
                v=4095-(2047+dv) if side==0 else 2047
                word=struct.pack('>BHHBBB',23+side,origins[side],v<<4,0,21,21)
                lo,hi=struct.unpack('<II',word)
                rows.append((7+side,op,0,0,us+side*offset,0,0,lo,hi,1))
            return rows
        def detect(first,second,*,delay=900,offset=350,early=True,follow=0,last=2):
            rows=[None]*46+pair(1,1000,0)
            rows+=pair(5,3000,first,offset)+pair(1,3000+delay,second)
            rows+=pair(5,6000,0)+pair(1,6900,follow)+pair(5,9000,0)[:last]
            return leg_pair_review.cuts(rows,len(rows),origins,early=early)
        self.assertEqual(detect(9,12),{7:52})
        self.assertEqual(detect(-9,-12),{8:53})
        self.assertEqual(detect(9,12,early=False),{})
        self.assertEqual(detect(9,12,follow=12,early=False),{7:56})
        self.assertEqual(detect(9,12,follow=12),{7:52})
        self.assertEqual(detect(-8,-12,follow=-11,last=1),{})
        for a,b in ((9,9),(11,9),(9,-12),(8,15)):
            self.assertEqual(detect(a,b),{})
        for delay in (499,1801):
            self.assertEqual(detect(9,12,delay=delay),{})
        self.assertEqual(detect(9,12,offset=851),{})

    def test_pair_stop_interleaving(self):
        def axis(i,offset):
            raw=bytes.fromhex(f'{i:02x}80007ff8001514')
            return struct.pack('<6I',i,4,16,1,1,0)+b''.join(
                struct.pack('<III8s',t,t+150,t+300,raw)
                for t in range(offset,51000,3000))
        left,right=axis(7,0),axis(8,350)
        data=pair_stop(left+right)
        self.assertEqual(data['fd_span_us'],650)
        self.assertEqual(data['query_rx_offset_us'],[350,350])
        self.assertFalse(data['active_stop_verified'] or data['sync_verified'] or data['motion_permitted'])
        # 两份单轴记录均合规，但共用 Master 0 时先发后收必须严格串行。
        for bad in (left+axis(8,250),left+axis(8,300),right+left,left+left,left+right[:-1]):
            with self.assertRaises(ValueError):
                pair_stop(bad)
        late=bytearray(left+right)
        struct.pack_into('<I',late,364+24+8,1200)
        with self.assertRaisesRegex(ValueError,'时隙'):
            pair_stop(late)

    def test_supported_starts(self):
        lifts = [dict(id=7,start=35257,observed_codes=[35240,35257],peak_deg=.3716),
                 dict(id=8,start=28780,observed_codes=[28780,28791],peak_deg=.2404)]
        axes = {7:dict(codes=[35263]*2),8:dict(codes=[28736]*2)}
        r = leg_stops.compare_starts(axes,lifts)
        self.assertEqual([v['extension_delta_codes'] for v in r['axes'].values()], [6,44])
        self.assertTrue(all(v['outside_previous_span'] for v in r['axes'].values()))
        self.assertFalse(r['motion_permitted'] or r['powered_pair_verified'])
        axes[8]['codes'] = [28791]*2
        self.assertFalse(leg_stops.compare_starts(axes,lifts)['axes'][8]['outside_previous_span'])
        for invalid in ([28790,28791],[65535]*2,[-1]*2):
            axes[8]['codes'] = invalid
            with self.assertRaises(ValueError):
                leg_stops.compare_starts(axes,lifts)

    def test_leg_stop_rejects_short_or_wrong_history(self):
        with self.assertRaises(ValueError):
            leg_stops.measure(bytes(20607))
        for capacity in (256,512):
            record = bytearray(128+40*capacity)
            struct.pack_into('<8I', record, 0, 0x50554c31,7,1829,42000,2,capacity+1,1,13)
            with self.assertRaisesRegex(ValueError, '记录头'):
                leg_stops.measure(record)
            struct.pack_into('<I',record,20,75)
            struct.pack_into('<I',record,40,35257)
            with self.assertRaisesRegex(ValueError, '失能'):
                leg_stops.measure(record)
            struct.pack_into('<I',record,4,8)
            struct.pack_into('<I',record,44,28780)
            with self.assertRaisesRegex(ValueError, '上收'):
                leg_stops.measure(record)

    def test_release_motion(self):
        # A rebound can hide a larger drop if only the last position is used.
        rows=[(4000,9,0,0),(7000,2,0,0),(10000,8,0,0)]
        info=supported.release_motion(1000,6,rows)
        self.assertEqual(info['extra_up_codes'],3)
        self.assertEqual(info['max_drop_codes'],7)
        self.assertEqual(info['max_drop_after_ack_us'],6000)
        self.assertEqual(info['max_sample_gap_us'],3000)
        for invalid in ([],rows[::-1],rows+rows[-1:]):
            with self.assertRaises(ValueError):
                supported.release_motion(1000,6,invalid)

    def test_reference_gaps(self):
        def capture(left, right):
            rows = []
            for k,(a,b) in enumerate(zip(left,right)):
                for axis,code in ((7,a),(8,b)):
                    rows.append(dict(us=k*3000+(axis-7)*600, id=axis,
                                     raw=f'{axis:02x}{code:04x}8008001310'))
            return rows

        records = capture([37505]*4,[26521]*4)
        self.assertNotIn('bare_20261218', supported.paired(records))
        result = supported.paired(records, bare_20261218=True)
        self.assertEqual(result['max_delta_difference_deg'],0)
        pair = result['bare_20261218']
        self.assertAlmostEqual(pair['extension_left_minus_right']['end_deg'],-1.814126,places=5)
        self.assertEqual(pair['remaining_left_minus_right']['peak_abs_deg'],0)
        self.assertFalse(pair['sync_verified'] or pair['motion_permitted'])
        # Same rate, opposed encoders, and 600 us sampling offset.
        records = capture([33968,33973,33978,33983],[30140,30135,30130,30125])
        pair = supported.paired(records,bare_20261218=True)['bare_20261218']
        self.assertAlmostEqual(pair['extension_left_minus_right']['peak_abs_deg'],0)
        self.assertAlmostEqual(pair['remaining_left_minus_right']['end_deg'],-1.814126,places=5)
        # Unpaired outlier before the common time window must remain visible.
        records = capture([33967,33973,33978,33983],[30140,30135,30130,30125])
        pair = supported.paired(records,bare_20261218=True)['bare_20261218']
        self.assertEqual(pair['axes'][7]['outside_samples'],1)
        self.assertEqual(pair['axes'][7]['first_outside_us'],0)
        del records[3]
        with self.assertRaises(ValueError):
            supported.paired(records,bare_20261218=True)

    def test_hanging_ruler(self):
        # A projection of half the crank length gives -120 degrees on either side.
        for axis,a,b,sign in ((7,33968,37505,-1),(8,30141,26521,1)):
            ref=static_calibration.leg_reference(axis,[a]*2,[b]*2)
            obs=static_calibration.hanging_ruler(ref,49.5,1)
            self.assertEqual(obs['motor_sign'],sign)
            self.assertAlmostEqual(obs['hanging_estimate_deg'],-120)
            self.assertAlmostEqual(obs['ground_estimate_deg'],ref['observed_span_deg']-120)
            p=(b/65535-.5)*25
            self.assertAlmostEqual(sign*(p-obs['zero_estimate_rad']),-2.09439510239)
            lo,hi=obs['zero_rounding_interval_rad']
            self.assertLess(lo,obs['zero_estimate_rad'])
            self.assertLess(obs['zero_estimate_rad'],hi)
            self.assertGreater(obs['rounding_only_max_deg'],.6)
            self.assertFalse(obs['zero_verified'] or obs['motion_permitted'])
            self.assertIsNone(ref['absolute_zero_rad'])
            rough=static_calibration.hanging_ruler(ref,49.5)
            self.assertEqual(rough['zero_estimate_rad'],obs['zero_estimate_rad'])
            self.assertIsNone(rough['zero_rounding_interval_rad'])
            self.assertIsNone(rough['rounding_only_max_deg'])
            self.assertFalse(rough['zero_verified'] or rough['motion_permitted'])
            for x,d in ((99,None),(99,1),(0,0),(-80,1),(float('nan'),1),(40,float('inf'))):
                with self.assertRaises(ValueError):
                    static_calibration.hanging_ruler(ref,x,d)

    def test_static_legs(self):
        for axis,a,b in ((7,33968,37505),(8,30141,26521)):
            ref=static_calibration.leg_reference(axis,[a,a],[b,b])
            self.assertIsNone(ref['absolute_zero_rad'])
            self.assertIsNone(ref['soft_limits_rad'])
            self.assertEqual(ref['span_codes'],abs(b-a))
            for x,y in (([a],[b]),([a,a+1],[b,b]),([b,b],[a,a]),([a,a],[b,b-1])):
                with self.assertRaises(ValueError):
                    static_calibration.leg_reference(axis,x,y)

    def test_ground_angles(self):
        axes = {7: dict(codes=[33968]*2), 8: dict(codes=[30141]*2)}
        legs = []
        for axis, sign, start, stop, q in [(7,-1,33965,37527,-40),(8,1,30159,26510,-37.5)]:
            legs.append(dict(id=axis,sign=sign,ground_encoder_rad=start*25/65535-12.5,
                             stop_pose_encoder_rad=stop*25/65535-12.5,
                             encoder_travel_magnitude_deg=abs(stop-start)*25/65535*180/3.141592653589793,
                             ground_photo_estimate_deg=q,ground_from_second_pose_deg=-40))
        def check():
            return supported.ground_angles(axes,dict(legs=legs),
                dict(mode=3,cad_raised_rad=-1.8096325,home_tol_rad=.005))
        result=check()
        self.assertFalse(result['motion_permitted'])
        a,b=result['legs']
        self.assertAlmostEqual(a['extension_deg'],.066,places=3)
        self.assertAlmostEqual(b['extension_deg'],.393,places=3)
        self.assertFalse(result['estimates']['ground_photo_estimate_deg']['common_home_possible'])
        self.assertTrue(result['estimates']['ground_from_second_pose_deg']['common_home_possible'])
        axes[7]['codes'][1]+=1
        with self.assertRaises(ValueError):
            check()
        axes[7]['codes'][1]-=1
        legs[1]['sign']=-1
        with self.assertRaises(ValueError):
            check()

    @classmethod
    def setUpClass(cls):
        with tempfile.TemporaryDirectory() as d:
            files = [Path(d)/f'{mode}.bin' for mode in log.MODES]
            subprocess.run([str(CHECK), *files], check=True, timeout=8)
            cls.records = {mode: path.read_bytes() for mode,path in zip(log.MODES,files)}

    def test_read_actual_c_format(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d)/'record.bin'
            subprocess.run([str(CHECK), path], check=True, timeout=8, capture_output=True)
            result, rows = log.decode(path.read_bytes())
            self.assertFalse(result['control_completed'])
            self.assertEqual([r[:2] for r in rows], [(1000, 7), (2000, 8), (4200, 7)])
            self.assertEqual(result['reason'], '回包异常')

    def test_four_axis_windows(self):
        # Independent interlock inputs. A single bad sample affects 16 overlapping windows.
        with tempfile.TemporaryDirectory() as d:
            path = Path(d)/'trace.bin'
            def replay(axis=None):
                trace = bytearray(struct.pack('<II',4096,0))
                for k in range(1024):
                    for motor in range(5,9):
                        us = k*3000+(motor-5)*400
                        v = 2070 if k==500 and axis==motor else 2048
                        raw = bytes([motor,128,0,v>>4,(v&15)*16+8,0,21,20])
                        trace.extend(struct.pack('<II8s',us,us+250,raw))
                path.write_bytes(trace)
                return json.loads(subprocess.check_output(
                    [str(CHECK),'--four-axis-windows',path],timeout=8))
            self.assertEqual(replay(),dict(windows=1009,quiet=1009,interrupted=0))
            for axis in range(5,9):
                self.assertEqual(replay(axis),dict(windows=1009,quiet=993,interrupted=16))

    def test_stage_records(self):
        for mode,data in self.records.items():
            result, rows = log.decode(data)
            self.assertEqual(result['program'], log.MODES[mode])
            self.assertTrue(result["control_completed"])
            self.assertFalse(result["step_verified"] or result["motion_permitted"])
            self.assertEqual(len(rows), 2*(result['ticks']-9))
            self.assertEqual(result['max_leg_gap_us'], [4000,4000])
            self.assertTrue(all(bytes.fromhex(r[2])[0] < 16 for r in rows[-36:]))
            if mode == 4:
                labels = {e['stage']:e['name'] for e in result['events']}
                self.assertEqual((labels[20],labels[23]),('双腿上收','受控下放'))
            if mode == 3:
                self.assertEqual(sum(e['stage']==10 for e in result['events'] if not e['flags'] & 1024),2)

    def test_pair_direction(self):
        for mode, wrong in ((4,1),(1,4)):
            data = bytearray(self.records[mode])
            struct.pack_into('<I', data, 8, wrong)
            with self.assertRaisesRegex(ValueError, '方向'):
                log.decode(data)
        result, rows = log.decode(self.records[4])
        base = log.HEADER.size + log.N*log.EVENT.size
        disable = next(e['us'] for e in result['events'] if e['stage'] == 25)
        for axis in (7,8):
            data = bytearray(self.records[4])
            last = max(i for i,(t,a,_) in enumerate(rows) if a == axis and t <= disable)
            origin = bytes.fromhex(rows[axis-7][2])[1:3]
            offset = base + last*log.RX.size + 5
            data[offset:offset+2] = origin
            with self.assertRaisesRegex(ValueError, '余量'):
                log.decode(data)

    def test_paired_relative_strokes(self):
        result,rows=log.decode(self.records[4])
        self.assertFalse(result['sync_verified'])
        up,down=(result['strokes'][key] for key in ('outbound','return'))
        self.assertEqual((up['direction'],down['direction']),('上收','伸出'))
        self.assertTrue(up['both_progressed'] and down['both_progressed'])
        self.assertAlmostEqual(up['travel_deg'][7],1.72,delta=.04)
        self.assertAlmostEqual(down['travel_deg'][8],.86,delta=.04)
        self.assertGreater(up['max_relative_gap_deg'],0)
        # A missing reply must not be bridged by interpolation.
        start=next(e['us'] for e in result['events'] if e['stage']==20)
        lost=next(k for k,(us,i,_) in enumerate(rows) if us>start+8000 and i==7)
        metrics=log.pair_strokes(result['events'],rows[:lost]+rows[lost+1:],4)
        self.assertFalse(metrics['outbound']['available'])
        self.assertTrue(metrics['return']['available'])

    def test_interrupted_observation(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d)/'interrupted.bin'
            subprocess.run([str(CHECK), '--interrupted', path], check=True, timeout=8)
            result, rows = log.decode(path.read_bytes())
        self.assertFalse(result['control_completed'])
        obs = result['stop_observation']
        self.assertFalse(obs['active_stop_verified'])
        self.assertIsNone(obs['stop_source'])
        self.assertEqual(obs['board_still_us'], 72000)
        self.assertEqual(obs['legs'][7]['first_disabled_after_us'],1100)
        self.assertEqual(obs['legs'][8]['first_disabled_after_us'],1900)
        self.assertEqual(obs['legs'][7]['peak_abs_delta_codes'],6)
        self.assertEqual(obs['legs'][7]['final_delta_codes'],0)
        events = result['events']
        self.assertIsNone(log.stop_observation(events,rows,2,0))
        self.assertIsNone(log.stop_observation(events,rows,0,4)['board_still_us'])
        gap = rows[:-9]+rows[-8:]
        self.assertIsNone(log.stop_observation(events,gap,0,0)['board_still_us'])
        short = rows[:-4]
        self.assertIsNone(log.stop_observation(events,short,0,0)['board_still_us'])
        self.assertIsNone(log.stop_observation(events,[r for r in rows if r[1]==7],0,0)['board_still_us'])

    def test_damaged_records(self):
        data = self.records[1]
        rx = log.HEADER.size+log.N*log.EVENT.size
        n = log.HEADER.unpack_from(data)[12]
        for offset, value in ((0, 1), (20, 1), (7*4, 49), (16*4+8, 0), (12*4, 78), (23*4, 4),
                              (log.HEADER.size+7*32+12, 0), (log.HEADER.size+5*32+4, 22),
                              (rx+4, 5), (rx+4, 8), (rx+32*log.RX.size+4, 7),
                              (rx+(n-1)*log.RX.size+4, 7)):
            bad = bytearray(data)
            struct.pack_into('<I', bad, offset, value)
            with self.assertRaises(ValueError, msg=offset):
                log.decode(bad)
        with self.assertRaises(ValueError):
            log.decode(data[:-1])

    def test_still_span(self):
        data = bytearray(self.records[1])
        n = log.HEADER.unpack_from(data)[12]
        for i in (0, 31, 32, 35):
            start = log.HEADER.size+log.N*log.EVENT.size+i*log.RX.size+5
            p, = struct.unpack_from('>H', data, start)
            moved = bytearray(data)
            struct.pack_into('>H', moved, start, p+2)
            with self.assertRaises(ValueError):
                log.decode(moved)
        offset = log.HEADER.size+log.N*log.EVENT.size+(n-1)*log.RX.size+5
        p, = struct.unpack_from('>H', data, offset)
        struct.pack_into('>H', data, offset, p+1)
        self.assertTrue(log.decode(data)[0]['control_completed'])
        struct.pack_into('>H', data, offset, p+2)
        with self.assertRaises(ValueError):
            log.decode(data)

    def test_single_axis(self):
        data = bytearray(ax.HEAD.size+ax.CAP*ax.FRAME.size)
        ax.HEAD.pack_into(data, 0, 5, 1, 0, 0, 0, 0, 0, 0, 0x595a4131, 0, 0, 0, 0, 1)
        self.assertFalse(ax.decode(data, 5, 1)['motion_permitted'])
        for axis, sign in ((6, 1), (5, -1)):
            with self.assertRaises(ValueError):
                ax.decode(data, axis, sign)
        ax.HEAD.pack_into(data, 0, 5, 0, 19, 6, 0, 0, 1, 1, 0x595a4131, 3, 400, 3, 9, 1)
        for i in range(19):
            us = (i+1)*3000
            raw = bytes([21 if i < 2 else 5, 128, int(i > 0), 128, 8, 0, 22, 23])
            lo, hi = [(0xffffffff, 0xfcffffff), (0x10500080, 0xff001111),
                      (0xffffffff, 0xfdffffff)][i] if i < 3 else (0xcc0005, 0)
            ax.FRAME.pack_into(data, ax.HEAD.size+i*ax.FRAME.size, us, us+100, us+320,
                               5 if i < 3 else 0x7ff, lo, hi, *struct.unpack('<II', raw),
                               3 if not i else 4 if i == 1 else 5)
        result = ax.decode(data, 5, 1)
        self.assertEqual(result['signed_delta_codes'], 1)
        self.assertFalse(result['active_stop_verified'])
        self.assertEqual(result['fd_to_first_disabled_reply_us'],220)
        self.assertEqual(result['fd_to_quiet_end_us'],48220)
        for leg,sign in ((7,-1),(8,1)):
            leg_data = bytearray(data)
            struct.pack_into('<I',leg_data,0,leg)
            struct.pack_into('<i',leg_data,ax.HEAD.size-4,sign)
            for i in range(19):
                offset=ax.HEAD.size+i*ax.FRAME.size
                if i<3:
                    struct.pack_into('<I',leg_data,offset+12,leg)
                else:
                    struct.pack_into('<I',leg_data,offset+16,0xcc0000+leg)
                leg_data[offset+24]=leg+(16 if i<2 else 0)
                struct.pack_into('>H',leg_data,offset+25,32768+sign*([0,8,11][i] if i<3 else 2))
            observed=ax.decode(leg_data,leg,sign)
            self.assertEqual(observed['extra_travel_after_last_enabled_codes'],3)
            self.assertEqual(observed['return_from_peak_codes'],9)
            self.assertEqual(observed['max_abs_excursion_after_last_enabled_codes'],6)
            self.assertEqual(observed['final_along_command_codes'],2)
            self.assertFalse(observed['active_stop_verified'])
        offset = ax.HEAD.size+18*ax.FRAME.size+25
        struct.pack_into('>H', data, offset, 32770)
        self.assertEqual(ax.decode(data, 5, 1)['quiet_span_codes'], 1)
        struct.pack_into('>H', data, offset, 32771)
        with self.assertRaises(ValueError):
            ax.decode(data, 5, 1)
        struct.pack_into('>H', data, offset, 32769)
        data[ax.HEAD.size+24] = 22
        with self.assertRaises(ValueError):
            ax.decode(data, 5, 1)

    def test_sa_transition(self):
        a = dict(ms=80, enabled=True, sa=3, held=False, forward=0, extend=0,
                 word='0x83000800', breaks=0, age=0)
        b = dict(a, ms=104, enabled=False, sa=0, breaks=1, age=24)
        def capture(mid=823, flag=1, down=151):
            data = bytearray(48004)
            struct.pack_into('<I', data, 0, 4)
            for i,(sa,f) in enumerate([(1493,1),(mid,flag),(823,1),(down,1)]):
                struct.pack_into('<3I', data, 4+12*i, 86+14*i, sa | (151<<16), f)
            return data
        self.assertEqual(supported.sa_drops([a,b],capture())[0]['delay_ms'], 4)
        for data in (capture(flag=3), capture(flag=5), capture(mid=1493),
                     capture(down=1493), capture()[:-1]):
            with self.assertRaises(ValueError):
                supported.sa_drops([a,b],data)
        for change in (dict(ms=105),dict(word='0x84000000'),dict(age=100),dict(breaks=0)):
            with self.assertRaises(ValueError):
                supported.sa_drops([a,dict(b,**change)],capture())

    def test_profiles_and_stop(self):
        for profile, (_, magic, _, fixed) in kb.BENCH.items():
            writes = []
            words = [magic, 0, 3 << 20]
            memory = SimpleNamespace(read_memory_block32=lambda a,n: words,
                                     write32=lambda a,v: writes.append(v), flush=lambda: None)
            link = kb.Dap(memory, 0x20001234, True, profile)
            c = kb.Controls()
            c.profile = fixed
            c.frame(link)
            words[2] |= 1 << 24
            with self.assertRaises(RuntimeError):
                link.send(kb.encode(2, 0, True))
            c.armed = True
            c.keys = {"space", "g"}
            c.frame(link)
            self.assertEqual((writes[-1] >> 12) & 7, fixed)
            self.assertTrue(writes[-1] & 0x8000)
            words[2] = 2 << 24 | 3 << 20 | 25
            c.frame(link)
            self.assertFalse(c.armed)
            words[0] = 0x594b3208
            with self.assertRaises(RuntimeError):
                c.frame(link)


if __name__ == '__main__':
    unittest.main()
