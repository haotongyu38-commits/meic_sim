import unittest
from physim.tool_mcu import Selection, ToolMCU, tool_wire
from meic_livo.protocol import Drive, Flag, RUNNING, FAILED, HOLDING, CommandDecoder

CAP = Selection(2,1,0)
BALL = Selection(3,1,0)


class Tools(unittest.TestCase):
    def setUp(self):
        self.m = ToolMCU()
        self.m.feed(tool_wire(Drive(),1) + tool_wire(Drive(),2),0.)

    def test_grip_place(self):
        m = self.m
        for i,(flag,key) in enumerate([(Flag.ACQUIRE,"holding"),(Flag.PLACE,"released")]):
            seq = 3+i*3
            req = tool_wire(Drive(flag=flag),seq,seq,False,CAP)
            self.assertEqual(len(req),25)
            self.assertFalse(CommandDecoder().feed(req))
            self.assertFalse(m.feed(req[:8],.01))
            self.assertTrue(m.feed(req[8:],.01))
            self.assertEqual(m.status,RUNNING)
            self.assertIsNone(m.active_tool())
            m.feed(tool_wire(Drive(flag=flag),seq+1,seq,True,CAP),.01)
            self.assertEqual(m.active_tool()[0]["tcp"],"tcp_link")
            self.assertFalse(m.confirm(.01,seq,flag,{}))
            self.assertTrue(m.confirm(.01,seq,flag,{key:True}))
            self.assertIsNone(m.active_tool())
            m.feed(tool_wire(Drive(),seq+2),.01)
            self.assertEqual(bool(m.bits & HOLDING),i==0)

    def test_mutation(self):
        grip = Drive(flag=Flag.ACQUIRE)
        self.m.feed(tool_wire(grip,3,10,False,CAP),.01)
        self.m.feed(tool_wire(grip,4,10,True,BALL),.02)
        self.assertEqual(self.m.status,FAILED)
        self.assertEqual(self.m.fault,7)
        self.assertIsNone(self.m.active_tool())

    def test_crc_and_timeout(self):
        grip = Drive(flag=Flag.ACQUIRE)
        req = bytearray(tool_wire(grip,3,10,False,CAP))
        req[-3] ^= 1
        self.assertFalse(self.m.feed(req,.01))
        self.m.feed(tool_wire(grip,4,10,False,CAP),.02)
        self.m.feed(tool_wire(grip,5,10,True,CAP),.03)
        self.assertFalse(self.m.confirm(.20,10,Flag.ACQUIRE,{"holding":True}))
        self.assertIsNone(self.m.active_tool())

    def test_unknown_slot(self):
        self.m.feed(tool_wire(Drive(flag=Flag.ACQUIRE),3,10,False,Selection(2,1,2)),.01)
        self.assertEqual(self.m.fault,7)
