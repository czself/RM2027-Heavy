"""Replay stationary exchanges, including the measured ID 5 rejection."""
from pathlib import Path
import sys
import struct
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools/dm_trial'))
from decode_tracks import angle_samples, idle_trace, preflight_issue


class Preflight(unittest.TestCase):
    origins=(39177,34757)

    def setUp(self):
        self.events=[]
        for n in range(66):
            axis=5+n%2
            lo=(0x09330000 if n<2 else 0xcc0000)+axis
            pos=self.origins[n%2]
            a=lo if n<2 else (axis | (pos>>8)<<8 | (pos&255)<<16 | 128<<24)
            b=0 if n<2 else 0x12150008
            t=n*500
            self.events.append([axis,2 if n<2 else 1,t,t+120,t+469,lo,0,a,b,1])

    def test_speed(self):
        for code in (2044,2045,2050,2051):
            e=self.events[12]
            e[7]=(e[7]&0xffffff)|((code>>4)<<24)
            e[8]=0x12150008|((code&15)<<4)
            issue=preflight_issue(self.events,self.origins)
            if 2045<=code<=2050:
                self.assertIsNone(issue)
            else:
                self.assertEqual((issue['event'],issue['axis'],issue['problem'],issue['speed_raw']),
                                 (13,5,'speed',code))

    def test_bracketed(self):
        for indices,code,allowed in [([12],2044,True),([32],2051,True),([2],2044,False),
                                     ([12,14],2044,False),([12,28],2051,False),
                                     ([34],2044,False),([13],2044,False),([12],2043,False)]:
            rows=[e.copy() for e in self.events]
            for idx in indices:
                rows[idx][7]=(rows[idx][7]&0xffffff)|((code>>4)<<24)
                rows[idx][8]=0x12150008|((code&15)<<4)
            self.assertEqual(preflight_issue(rows,self.origins,True) is None,allowed)
            if allowed:
                rows[indices[0]+2][7]+=1<<16
                self.assertEqual(preflight_issue(rows,self.origins,True)['problem'],'position')

    def test_unstable_bracket(self):
        for n in (10,12,14):
            rows=[e.copy() for e in self.events]
            rows[12][7]=(rows[12][7]&0xffffff)|(127<<24)
            rows[12][8]=0x121500c8
            rows[n][7]+=1<<16
            self.assertIsNotNone(preflight_issue(rows,self.origins,True))

    def test_long_capture(self):
        data=bytearray(struct.pack('<II',4096,0))
        for n in range(4096):
            data.extend(struct.pack('<II8B',n*750,n*750+320,5+n%4,1,0,128,8,0,20,20))
        self.assertTrue(all(row['passed'] for row in idle_trace(data).values()))
        def spike(k):
            data[8+16*4*k+11:8+16*4*k+13]=bytes([127,200])
        spike(4)
        self.assertTrue(idle_trace(data)[5]['passed'])
        for k in range(5,181):
            spike(k)
        result=idle_trace(data)[5]
        self.assertEqual(result['outliers'],177)
        self.assertEqual(result['last16_outliers'],0)
        self.assertFalse(result['passed'])
        data[16]=21
        with self.assertRaises(ValueError):
            idle_trace(data)

    def test_angle_registers(self):
        blob=bytearray(struct.pack('<I',4096))
        keys=(30,31,32,33,34,35,36,37,55,56,59,60,61,62,80,81)
        for n in range(4096):
            reg=keys[n//2%16] if n<64 else 80+n//2%2
            axis=5+n%2
            value=0.001 if axis==5 and reg==80 and n==64 else 0.0
            blob.extend(struct.pack('<IIf',(n+1)*400,(reg<<24)+0x330000+axis,value))
        result=angle_samples(blob)
        self.assertEqual(result[5][80]['count'],1010)
        self.assertAlmostEqual(result[5][80]['span_urad'],1000,places=3)
        self.assertEqual(result[6][80]['std_urad'],0)
        for offset in (4+64*12,8+64*12,12+64*12):
            damaged=bytearray(blob)
            struct.pack_into('<I',damaged,offset,0x7fc00000)
            with self.assertRaises(ValueError):
                angle_samples(damaged)

    def test_faults(self):
        for field,value,reason in [(9,0,'exchange'),(0,6,'sequence'),(8,0x1215ff08,'torque'),
                                   (8,0x28150008,'temperature'),(7,self.events[12][7]+(2<<16),'position')]:
            rows=[e.copy() for e in self.events]
            rows[12][field]=value
            self.assertEqual(preflight_issue(rows,self.origins)['problem'],reason)
        self.assertEqual(preflight_issue(self.events[:-1],self.origins)['problem'],'incomplete')


if __name__=='__main__':
    unittest.main()
