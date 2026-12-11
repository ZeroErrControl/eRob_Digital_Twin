"""Narrow r3 compatibility checks of the low-level discrete entry (pp_setpoint(immediate=False) +
poll_pp_handoff) on the memory SDO plant; never open hardware. Since V2.1.0-rc4 (2026-11-04) jobs use
the immediate handshake only, so the job-level rearm tests were retired (see CHANGELOG)."""
import unittest
from unittest.mock import patch
from test_pp_discrete import Clock, fixture, mover, run_mover, co, jobs


class AckRearmTests(unittest.TestCase):
    def test_jobs_send_no_rearm_and_no_discrete_trigger(self):
        c=Clock();s,p=fixture(c)
        with patch.object(co,'time',c),patch.object(jobs,'time',c):
            m=mover(s);run_mover(m,c)
        self.assertTrue(m.done);self.assertNotIn('ack_rearm',m.command)
        self.assertEqual([v for _,i,v in p[11].writes if i==0x6040],[47,63,47])

    def test_halt_disable_bit4_target_and_close_reject_writes(self):
        for action in ('halt','disable','bit4','target','close'):
            c=Clock();s,p=fixture(c);plant=p[11];plant.stuck_ack=True
            with self.subTest(action=action),patch.object(co,'time',c):
                command=s.pp_setpoint(1000,1,immediate=False)
                if action=='halt':plant.values[0x6040]|=0x100
                elif action=='disable':plant.values[0x6040]=6
                elif action=='bit4':plant.values[0x6040]|=0x10
                elif action=='target':plant.values[0x607a]=1001
                else:
                    with patch.object(s.network,'disconnect'),patch.object(s.pp_diagnostics,'save'):s.close()
                count=len(plant.writes)
                with self.assertRaises(RuntimeError):
                    s.poll_pp_handoff(command,arrival_confirmed=True,deadline=c.now+10)
                self.assertEqual(len(plant.writes),count)
                self.assertNotIn('ack_rearm',command)

    def test_cancel_or_replacement_during_rearm_read_is_not_revived(self):
        for action in ('halt','replace'):
            c=Clock();s,p=fixture(c);plant=p[11];plant.stuck_ack=True
            with self.subTest(action=action),patch.object(co,'time',c):
                command=s.pp_setpoint(1000,1,immediate=False)
                original=s.read;injected=False;replacement=None
                def read(ref):
                    nonlocal injected,replacement
                    value=original(ref)
                    if ref=='Controlword' and not injected:
                        injected=True
                        if action=='halt':s.send_halt()
                        else:
                            s.cancel_pp_handoff(11,'test_replace')
                            replacement=({'value':1000},1000);s._pending_pp[11]=replacement
                    return value
                with patch.object(s,'read',read):
                    with self.assertRaises(RuntimeError):
                        s.poll_pp_handoff(command,arrival_confirmed=True,deadline=c.now+10)
                self.assertNotIn('ack_rearm',command)
                self.assertFalse(any(i==0x6040 and v==47 for _,i,v in plant.writes))
                self.assertEqual(command['handoff_stage'],'aborted')
                if action=='halt':self.assertTrue(plant.values[0x6040]&0x100)
                else:self.assertIs(s._pending_pp[11],replacement)

    def test_measured_arrival_and_bit10_are_both_required(self):
        for missing in ('arrival','bit10'):
            c=Clock();s,p=fixture(c);p[11].stuck_ack=True
            with self.subTest(missing=missing),patch.object(co,'time',c):
                command=s.pp_setpoint(1000,1,immediate=False)
                original=s.read
                def read(ref):
                    value=original(ref)
                    return value&~0x400 if ref=='Statusword' and missing=='bit10' else value
                count=len(p[11].writes)
                with patch.object(s,'read',read):
                    self.assertFalse(s.poll_pp_handoff(command,arrival_confirmed=missing!='arrival',deadline=c.now+10))
                self.assertEqual(len(p[11].writes),count);self.assertNotIn('ack_rearm',command)



if __name__=='__main__':unittest.main()
