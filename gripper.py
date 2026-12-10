"""IODD parsing and simulated gripper logic (no ROS or MQTT here, so it is testable)."""
import xml.etree.ElementTree as ET

NS = {'i': 'http://www.io-link.com/IODD/2010/10'}
XSI_TYPE = '{http://www.w3.org/2001/XMLSchema-instance}type'


def name_of(element):
    return element.find('i:Name', NS).get('textId').removeprefix('TI_')


def parse_iodd(path):
    root = ET.parse(path).getroot()
    def bits(tag):
        return {name_of(r): int(r.get('bitOffset'))
                for r in root.find(f'.//i:{tag}', NS).iterfind('.//i:RecordItem', NS)}
    params = {}
    for v in root.iterfind('.//i:Variable', NS):
        kind = v.find('i:Datatype', NS)
        assert kind.get(XSI_TYPE) == 'UIntegerT', 'unsupported datatype'
        default = int(v.get('defaultValue', 0))
        params[name_of(v)] = {'index': int(v.get('index')), 'access': v.get('accessRights'),
                              'max': 2 ** int(kind.get('bitLength')) - 1, 'value': default}
    return bits('ProcessDataIn'), bits('ProcessDataOut'), params


class Gripper:
    TRAVEL_S = 0.8

    def __init__(self, path):
        self.pd_in, self.pd_out, self.params = parse_iodd(path)
        self.status = dict.fromkeys(self.pd_in, False)
        self.status['GripperOpen'] = True
        self.motion = None          # (target, finish_time)
        self.part_present = True    # simulation hook

    def byte(self):
        return sum(1 << self.pd_in[n] for n, on in self.status.items() if on)

    def command(self, cmd, now):
        if not isinstance(cmd, dict) or set(cmd) - set(self.pd_out):
            raise ValueError('unknown command field')
        if any(type(v) is not bool for v in cmd.values()):
            raise ValueError('command values must be true/false')
        close, open_ = cmd.get('CmdClose', False), cmd.get('CmdOpen', False)
        if close and open_:
            raise ValueError('conflicting CmdClose and CmdOpen rejected')
        if not (close or open_):
            return
        target = 'close' if close else 'open'
        done = (self.status['GripperOpen'] if open_ else
                self.status['GripperClosed'] or self.status['PartGripped'])
        if (self.motion and self.motion[0] == target) or (not self.motion and done):
            return
        self.status = dict.fromkeys(self.pd_in, False)
        self.motion = (target, now + self.TRAVEL_S)

    def update(self, now):
        if not self.motion or now < self.motion[1]:
            return
        if self.motion[0] == 'open':
            self.status['GripperOpen'] = True
        else:  # holding a part stops the fingers before "fully closed"
            self.status['PartGripped' if self.part_present else 'GripperClosed'] = True
            self.params['CycleCounter']['value'] += 1
        self.motion = None

    def drop(self):
        if self.status['PartGripped']:
            self.status.update(PartGripped=False, GripperClosed=True)

    def write(self, name, value):
        p = self.params.get(name)
        if p is None:
            raise ValueError(f'unknown parameter {name}')
        if 'w' not in p['access']:
            raise ValueError(f'{name} is read-only')
        # the IODD gives no range; the unit is %, so 0..100 is our assumption
        if type(value) is not int or not 0 <= value <= min(100, p['max']):
            raise ValueError(f'{name} must be an integer 0..100')
        p['value'] = value
