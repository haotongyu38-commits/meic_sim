"""Optional MEIC v2 extended control endpoint. Standard firmware stays on 0x01."""
from pathlib import Path
from typing import NamedTuple
import xml.etree.ElementTree as ET
import yaml
from .mcu import VirtualMCU
from meic_livo.protocol import (CONTROL_TOOL, CONTROL, Decoder, Drive, Flag, EXECUTE,
                                encode, newer, RUNNING, HOLDING)

CONFIG = Path(__file__).resolve().parents[1]/"config/br_tools.yaml"
OBJECTS = {1:"block350",2:"top200",3:"ball"}


def load_tools(path=CONFIG):
    path = Path(path)
    cfg = yaml.safe_load(path.read_text())
    if cfg["schema"] != "meic_sim.tools.v1":
        raise ValueError("tool schema")
    robot = ET.parse(path.parent/cfg["urdf"])
    links = {n.get("name") for n in robot.findall("link")}
    joints = {n.get("name") for n in robot.findall("joint") if n.get("type") != "fixed"}
    if not cfg["slots"] or any(type(s) is not int or not 0 <= s <= 255 for s in cfg["slots"]):
        raise ValueError("invalid slot")
    for i, t in cfg["tools"].items():
        if (type(i) is not int or not 1 <= i <= 255 or t["tcp"] not in links
                or not set(t.get("flip",[])) <= set(t["objects"]) <= set(OBJECTS.values())):
            raise ValueError("invalid tool")
    for t in [*cfg["tools"].values(), cfg["climbing"]]:
        if not t["joints"] or not set(t["joints"]) <= joints:
            raise ValueError("missing moving joint")
    return cfg


class Selection(NamedTuple):
    object_type: int = 0
    tool_id: int = 0
    slot_id: int = 0


class ToolCommand(NamedTuple):
    seq: int
    task: int
    drive: Drive
    bits: int
    selection: Selection


def tool_wire(drive, seq, task=0, running=False, selection=Selection()):
    from meic_livo.protocol import PAYLOAD, HEADER, SOF
    frame = drive.wire(seq,task,running)
    fields = PAYLOAD[CONTROL].unpack_from(frame,len(SOF)+HEADER.size)
    return encode(CONTROL_TOOL,seq,*fields,*selection)


class ToolDecoder(Decoder):
    kind = CONTROL_TOOL
    last = None

    def feed(self, data):
        out = []
        for _, seq, (task,x,y,flag,bits,obj,tool,slot) in super().feed(data):
            try:
                drive = Drive(x/1000,y/1000,Flag(flag))
                if (not newer(seq,self.last) or
                        drive.wire(seq,task,bool(bits & EXECUTE)) != encode(CONTROL,seq,task,x,y,flag,bits)):
                    raise ValueError
            except ValueError:
                self.errors += 1
                continue
            self.last = seq
            out.append(ToolCommand(seq,task,drive,bits,Selection(obj,tool,slot)))
        return out


class ToolMCU(VirtualMCU):
    def __init__(self, config=CONFIG, **kw):
        super().__init__(tool=True, **kw)
        self.decoder = ToolDecoder()
        self.config = load_tools(config)
        self.selection = self.held = Selection()

    def feed(self, data, now=None):
        t = self.now if now is None else float(now)
        return self.tick(t) + super().feed(data,t)

    def _apply(self, cmd, now):
        flag, sel = cmd.drive.flag, cmd.selection
        if flag == Flag.STOP:
            self.selection = Selection()
            return super()._apply(cmd, now)
        if flag in (Flag.ACQUIRE,Flag.PLACE):
            tool = self.config["tools"].get(sel.tool_id,{})
            if (OBJECTS.get(sel.object_type) not in tool.get("objects",[])
                    or sel.slot_id not in self.config["slots"]
                    or (self.task and self.selection != sel)):
                self._inhibit(now,"tool_mismatch",7)
                return False
            if not self.task and ((flag == Flag.ACQUIRE and self.bits & HOLDING)
                                  or (flag == Flag.PLACE and (self.held != sel or not self.bits & HOLDING))):
                self._inhibit(now,"payload_mismatch",8)
                return False
        elif sel != Selection():
            self._inhibit(now,"unexpected_tool",7)
            return False
        accepted = super()._apply(cmd,now)
        if accepted and self.status == RUNNING:
            self.selection = sel
        return accepted

    def active_tool(self):
        if self.executing and self.status == RUNNING and self.selection.tool_id:
            return self.config["tools"][self.selection.tool_id], self.selection
        return None

    def confirm(self, now, task, flag, evidence):
        self.tick(now)
        if not super().confirm(now,task,flag,evidence):
            return False
        if flag == Flag.ACQUIRE:
            self.held = self.selection
        elif flag == Flag.PLACE:
            self.held = Selection()
        return True
