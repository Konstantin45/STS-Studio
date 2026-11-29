"""Native address changes and the effects of a missing reply, without a hardware bus."""
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import controls
import device


class ServoIdTests(unittest.TestCase):
    def setUp(self):
        self.node=1
        self.regs=bytearray(87)
        self.regs[55]=1
        self.sent=[]
        self.lost_reply=False
        self.ignore_id=False
        self.session=SimpleNamespace(selected=1,serial=object(),scanning=[],devices={1:self.ident(1)},
            seen_ids={1},revision=0)

    @staticmethod
    def ident(node):
        return dict(id=node,model="9.3",uid="bench-fixture")

    def probe(self,port,node):
        if node!=self.node:
            raise TimeoutError()
        return self.ident(node)

    def read(self,port,node,addr,n):
        self.assertEqual(node,self.node)
        return bytes(self.regs[addr:addr+n])

    def write(self,port,node,addr,data):
        self.assertEqual(node,self.node)
        self.sent.append((node,addr,data[0]))
        if addr==5:
            self.assertEqual(self.regs[55],0)
            if not self.ignore_id:
                self.node=data[0]
            if self.lost_reply: raise OSError("USB write completion lost")
        else:
            self.regs[addr]=data[0]

    def change(self,target=42,conflict=False):
        with patch.object(controls,"probe",self.probe), patch.object(controls,"read_registers",self.read), \
             patch.object(controls,"send_write",self.write), patch.object(controls,"require_free_id",
                    side_effect=ValueError("address in use") if conflict else None):
            return controls.change_servo_id(self.session,dict(id=1,new_id=target))

    def test_verified_change_after_lost_reply(self):
        self.lost_reply=True
        self.assertEqual(self.change()["id"],42)
        self.assertEqual(self.sent,[(1,55,0),(1,5,42),(42,55,1)])
        self.assertEqual(self.session.selected,42)
        self.assertEqual(self.session.seen_ids,{42})

    def test_rejected_address_write_relocks_old_address(self):
        self.ignore_id=True
        with self.assertRaisesRegex(OSError,"still responds"):self.change()
        self.assertEqual(self.session.selected,1)
        self.assertEqual(self.sent[-1],(1,55,1))

    def test_conflicts_and_active_torque_block_all_writes(self):
        with self.assertRaises(ValueError):self.change(conflict=True)
        with self.assertRaises(ValueError):self.change(254)
        self.regs[40]=1
        with self.assertRaises(ValueError):self.change()
        self.assertFalse(self.sent)

    def test_probe_with_and_without_adapter_echo(self):
        class Port:
            def __init__(self, echo, occupied=False, error_only=False):
                self.echo,self.occupied,self.error_only=echo,occupied,error_only
            def reset_input_buffer(self): self.data=b""
            def flush(self): pass
            @property
            def in_waiting(self): return len(self.data)
            def read(self,n):
                result,self.data=self.data[:n],self.data[n:]
                return result
            def write(self,frame):
                self.data=frame if self.echo else b""
                if self.occupied:
                    if frame[4]==1:
                        self.data+=frame  # PING status error 1 has the exact request bytes.
                    elif not self.error_only:
                        self.data+=b"\xff\xff\x2a\x05\x00\x09\x03\x2a\x9a"
                return len(frame)
        for echo in (True,False):
            device.require_free_id(Port(echo),42)
            for error_only in (True,False):
                with self.assertRaises(ValueError):
                    device.require_free_id(Port(echo,True,error_only),42)
