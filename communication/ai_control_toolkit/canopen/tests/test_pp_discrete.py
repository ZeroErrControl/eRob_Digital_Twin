"""Memory SDO plant for manual 5.6.2; no hardware and no inferred firmware fix."""
import math
from pathlib import Path
import struct
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import canopen
import zeroerr_canopen as co
import motion_jobs as jobs
import pp_diagnostics as diag


class Clock:
    def __init__(self): self.now=1000.
    def monotonic(self): return self.now
    perf_counter=monotonic
    def time(self): return 1793250000+self.now
    def sleep(self,seconds): self.now+=seconds


class Plant:
    def __init__(self,node,clock):
        self.id,self.clock=node,clock
        self.od=canopen.import_od(str(co.EDS),node)
        self.values={0x6040:15,0x6041:0x637,0x607a:1000,0x6064:1000,0x606c:0,
                     0x6061:1,0x603f:0,0x1001:0,0x6062:1000}
        self.position,self.target,self.last=1000.,1000,clock.now
        self.ack=False; self.finished_at=clock.now; self.velocity=0.
        self.early_ack=self.stuck_ack=self.stuck_motion=False
        # 0x6062 demand follows the accepted target; stall_at holds ordinals of accepted set-points that are
        # acknowledged but never started (10-29 signature); no_demand makes 0x6062 answer with an SDO abort.
        self.accepted=0; self.stall_at=set(); self.stalled=False; self.no_demand=False
        self.no_ack_at=set()  # accepted ordinals that get neither ACK nor a start
        self.speed=500.       # count/s, constant-speed model
        self.ack_delay=0.; self.writes=[]; self.frames=[]

    def advance(self):
        now=self.clock.now; dt=now-self.last; self.last=now
        control=self.values[0x6040]
        enabled=control&0xf==0xf
        delta=self.target-self.position
        if enabled and not control&0x100 and not self.stuck_motion:
            move=math.copysign(min(abs(delta),self.speed*dt),delta)
            self.position+=move; self.velocity=0 if self.position==self.target else math.copysign(self.speed,delta)
        else: self.velocity=0
        if self.position==self.target and self.finished_at is None: self.finished_at=now
        if self.ack and not control&0x10:
            if control&0x20 or self.early_ack or (not self.stuck_ack and self.finished_at is not None and now>=self.finished_at+self.ack_delay):
                self.ack=False
        status=0x237 if enabled else 0x40
        if enabled:
            if self.ack: status|=0x1000
            if self.position==self.target and not self.stalled: status|=0x400
        self.values.update({0x6041:status,0x6064:round(self.position),0x606c:round(self.velocity),
                            0x6062:round(self.target)})

    def transact(self,request):
        self.clock.sleep(.01); self.advance()
        cs,index,sub=struct.unpack_from('<BHB',request)
        if cs==0x40 and index==0x6062 and self.no_demand:
            response=struct.pack('<BHBI',0x80,index,sub,0x06020000)
        elif cs==0x40:
            value=self.od[index].encode_raw(self.values[index])
            response=struct.pack('<BHB',0x43|((4-len(value))<<2),index,sub)+value.ljust(4,b'\0')
        else:
            assert cs&0xe0==0x20
            value=self.od[index].decode_raw(request[4:4+4-((cs>>2)&3)])
            old=self.values[index]; self.values[index]=value
            self.writes.append((self.clock.now,index,value))
            if index==0x6040:
                if value&0x10 and not old&0x10:
                    self.accepted+=1
                    if self.accepted in self.no_ack_at: self.stalled=True
                    else:
                        self.stalled=self.accepted in self.stall_at
                        if not self.stalled: self.target=self.values[0x607a]
                        self.ack=True; self.finished_at=None
                if value&0xf!=0xf: self.ack=False; self.stalled=False
            response=struct.pack('<BHB4x',0x60,index,sub)
        self.frames.append((request.hex(),response.hex()))
        return response


def fixture(clock,ids=(11,)):
    s=object.__new__(co.Session)
    s.args=SimpleNamespace(stop_position_tolerance=1,stop_stable_seconds=.2)
    s.stage,s.current_object,s.operation='offline',None,None
    s.observed,s.observed_by_node={},{}
    s.nmt_requested,s.last_download=None,None
    s.command_log,s.api_log,s.last_halt_by_node=[],[],{}
    s.read_only=False; s.pp_diagnostics=diag.Recorder(None)
    s.network=diag.DiagnosticNetwork(s.pp_diagnostics)
    plants={i:Plant(i,clock) for i in ids}
    def send(message):
        i=message.arbitration_id-0x600
        s.network.notify(0x580+i,plants[i].transact(bytes(message.data)),clock.time())
    s.network.bus=SimpleNamespace(send=send,shutdown=lambda:None)
    s.nodes={}
    for i,plant in plants.items():
        client=co.ContextSdoClient(0x600+i,0x580+i,plant.od,s,i)
        client.network,client.MAX_RETRIES=s.network,1
        s.network.subscribe(0x580+i,client.on_response)
        s.nodes[i]=SimpleNamespace(id=i,object_dictionary=plant.od,sdo=client)
    s.node=s.nodes[ids[0]]
    return s,plants


CRITERIA={'position_window_count':1,'stable_tolerance_count':1,'stable_seconds':.2,
          'timeout_s':10.,'speed_tolerance_count_s':1}

def mover(s,node=11,points=(1500,)):
    m=jobs.Mover(s,node,[jobs.parse_point(str(p)) for p in points],1,dict(CRITERIA),1000.)
    m.q0=1000; m.profile={}; return m

def run_mover(m,clock):
    while not m.done:
        if m.phase=='pending': m.start_segment()
        else: m.step()
        clock.sleep(.02)


class DiscreteTests(unittest.TestCase):
    # V2.1.0-rc4 (2026-11-04): jobs (Mover) use the immediate handshake only. The job-level tests of the
    # discrete Mover were retired with it (see CHANGELOG); the low-level pp_setpoint(immediate=False) /
    # poll_pp_handoff tests below stay because that entry is kept for diagnosis.
    def test_early_ack_does_not_replace_arrival(self):
        c=Clock();s,p=fixture(c);p[11].early_ack=True
        with patch.object(co,'time',c),patch.object(jobs,'time',c):
            m=mover(s);m.start_segment();m.step()
            self.assertFalse(m.command['ack_pending']);self.assertFalse(m.done)
            self.assertNotEqual(p[11].position,1500)
            run_mover(m,c)
        self.assertEqual(m.segment['actual_at_arrival'],1500)

    def test_started_but_blocked_motion_keeps_original_deadline_and_halts(self):
        # Accepted target (0x6062 moved) but no motion: a started segment is never resent; the original
        # 10 s segment timeout applies and the axis gets a Halt.
        c=Clock();s,p=fixture(c);p[11].stuck_motion=True;p[11].early_ack=True
        with patch.object(co,'time',c),patch.object(jobs,'time',c):
            m=mover(s);m.start_segment();sent=m.t_command
            with self.assertRaises(jobs.JobFailure) as caught: run_mover(m,c)
            self.assertEqual(caught.exception.kind,'timeout')
            self.assertGreaterEqual(c.now-sent,10);self.assertLess(c.now-sent,10.2)
            jobs.halt_axes(s,[11])
            self.assertTrue(p[11].values[0x6040]&0x100)
        self.assertEqual(m.segment['start_check']['signal'],'demand')
        self.assertEqual(m.segment['pp_retriggers'],[])
        self.assertEqual(sum(i==0x607a for _,i,_ in p[11].writes),1)
        self.assertEqual(sum(i==0x6040 and v==63 for _,i,v in p[11].writes),1)

    def test_halt_and_disable_cancel_late_poll_without_writes(self):
        for mode in ('halt','disable'):
            c=Clock();s,p=fixture(c)
            with self.subTest(mode=mode),patch.object(co,'time',c):
                command=s.pp_setpoint(1500,1,immediate=False)
                if mode=='halt':s.send_halt()
                else:s.disable()
                n=len(p[11].writes)
                with self.assertRaises(RuntimeError):s.poll_pp_handoff(command)
                self.assertEqual(len(p[11].writes),n)

    def test_zero_and_one_count_displacements_finish_both_conditions(self):
        for target in (1000,1001,999):
            c=Clock();s,p=fixture(c)
            with self.subTest(target=target),patch.object(co,'time',c),patch.object(jobs,'time',c):
                m=mover(s,points=(target,));run_mover(m,c)
            self.assertFalse(m.command['ack_pending']);self.assertEqual(p[11].position,target)

    def test_default_low_level_keeps_immediate_update(self):
        c=Clock();s,p=fixture(c)
        with patch.object(co,'time',c):command=s.pp_setpoint(1500,1)
        self.assertEqual([v for _,i,v in p[11].writes if i==0x6040],[47,63,47])
        self.assertEqual(command['update_mode'],'immediate')
        self.assertIsNotNone(command['handshake_complete']);self.assertFalse(command['arrival_confirmed'])

    def test_two_segments_advance_only_after_handshake_and_arrival(self):
        c=Clock();s,p=fixture(c);p[11].ack_delay=.5
        with patch.object(co,'time',c),patch.object(jobs,'time',c):
            m=mover(s,points=(1500,1000));run_mover(m,c)
        self.assertEqual(len(m.segments),2)
        self.assertTrue(all(x['result']=='ok' for x in m.segments))
        self.assertGreaterEqual(m.segments[1]['setpoint_sent']['monotonic_s'],
                                m.segments[0]['pp_handshake_complete']['monotonic_s'])
        self.assertGreaterEqual(m.segments[1]['setpoint_sent']['elapsed_s'],
                                m.segments[0]['arrived_elapsed_s'])
        self.assertEqual([v for _,i,v in p[11].writes if i==0x607a],[1500,1000])
        self.assertEqual([v for _,i,v in p[11].writes if i==0x6040],[47,63,47,47,63,47])

    def test_halt_inserted_after_cw_read_prevents_clear(self):
        c=Clock();s,p=fixture(c);original=s.read;injected=False
        def read(ref):
            nonlocal injected
            value=original(ref)
            if ref=='Controlword' and value==31 and not injected:
                injected=True;s.send_halt()
            return value
        with patch.object(co,'time',c),patch.object(s,'read',read):
            with self.assertRaises(RuntimeError):s.pp_setpoint(1500,1,immediate=False)
        self.assertTrue(p[11].values[0x6040]&0x100)
        self.assertEqual([v for _,i,v in p[11].writes if i==0x6040], [15,31,287])

    def test_ctrl_c_group_halt_cancels_each_pending_axis(self):
        c=Clock();s,p=fixture(c,(10,11));result={'ok':True}
        with patch.object(co,'time',c),patch.object(jobs,'time',c):
            a,b=mover(s,10),mover(s,11)
            def body():a.start_segment();b.start_segment();raise KeyboardInterrupt()
            jobs.run_job(s,result,[10,11],'stop',body)
            self.assertTrue(result['cancelled']);self.assertFalse(s._pending_pp)
        self.assertTrue(all(x.values[0x6040]&0x100 for x in p.values()))


    def test_cancel_or_replace_during_ack_read_cannot_complete_old_command(self):
        for action in ('halt', 'replace'):
            c=Clock();s,p=fixture(c);original=s.read;injected=False;replacement=None
            with self.subTest(action=action),patch.object(co,'time',c):
                command=s.pp_setpoint(1000,1,immediate=False)
                def read(ref):
                    nonlocal injected,replacement
                    value=original(ref)
                    if ref=='Statusword' and not injected:
                        injected=True
                        if action=='halt':s.send_halt()
                        else:replacement=s.pp_setpoint(1100,1,immediate=False)
                    return value
                with patch.object(s,'read',read):
                    with self.assertRaises(RuntimeError):s.poll_pp_handoff(command)
                self.assertEqual(command['handoff_stage'],'aborted')
                self.assertTrue(command['ack_pending'])
                self.assertIsNone(command['handshake_complete'])
                n=len(p[11].writes)
                with self.assertRaises(RuntimeError):s.poll_pp_handoff(command)
                self.assertEqual(len(p[11].writes),n)
                if action=='halt':self.assertTrue(p[11].values[0x6040]&0x100)
                else:
                    self.assertIs(s._pending_pp[11][0],replacement)
                    self.assertTrue(replacement['ack_pending'])
                    self.assertEqual(replacement['handoff_stage'],'ack_low')

    def test_read_crossing_original_deadline_cannot_report_success(self):
        # Arrival history is pre-filled, so the crossing step would be accepted as arrived if the deadline
        # check came after the arrival check.
        c=Clock();s,p=fixture(c);original=s.read
        with patch.object(co,'time',c),patch.object(jobs,'time',c):
            m=mover(s,points=(1500,));m.start_segment()
            c.now=m.t_command+9.0
            p[11].position=1500.;p[11].velocity=0.
            self.assertFalse(m.arrival.update(c.now,1500,0))
            c.now=m.t_command+9.90
            def read(ref):
                value=original(ref)
                if ref=='SpdActual':c.sleep(.2)
                return value
            with patch.object(s,'read',read):
                with self.assertRaises(jobs.JobFailure) as caught:m.step()
            self.assertEqual(caught.exception.kind,'timeout')
            self.assertFalse(m.done);self.assertNotEqual(m.segment['result'],'ok')
            self.assertGreater(c.now-m.t_command,10.)
            self.assertEqual(sum(i==0x607a for _,i,_ in p[11].writes),1)


if __name__=='__main__':unittest.main()
