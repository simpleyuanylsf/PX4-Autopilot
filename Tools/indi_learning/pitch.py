"""Gazebo default world, x500_0 only. No vehicle commands."""
import sys, time, select, signal
from gz.transport13 import Node
from gz.msgs10.clock_pb2 import Clock
from gz.msgs10.entity_wrench_pb2 import EntityWrench
from gz.msgs10.entity_pb2 import Entity

mode=sys.argv[1:]
if mode not in ([],['clear'],['pair']):
    sys.exit('Usage: python3 pitch.py [pair|clear]')
node=Node()
topic='/world/default/wrench/'
off=node.advertise(topic+'clear',Entity)
on=node.advertise(topic+'persistent',EntityWrench)
target=Entity(name='x500_0::base_link',type=Entity.LINK)
msg=EntityWrench()
msg.entity.CopyFrom(target)
msg.wrench.torque.y=.03
stamp=None
def tick(c):
    global stamp
    stamp=c.sim.sec+c.sim.nsec*1e-9
node.subscribe(Clock,'/world/default/clock',tick)
def clear():
    for _ in range(3):
        if not off.publish(target):
            raise RuntimeError('clear publish failed')
        time.sleep(.04)
    print('已发送撤除指令',flush=True)
def wait(seconds):
    start=stamp
    deadline=time.monotonic()+seconds*6+5
    while stamp-start < seconds:
        if stamp<start or time.monotonic()>deadline:
            raise RuntimeError('仿真时钟异常')
        if sys.stdin.isatty() and select.select([sys.stdin],[],[],0)[0]:
            sys.stdin.readline()
            raise KeyboardInterrupt
        time.sleep(.002)
def stop(*_):
    raise KeyboardInterrupt
signal.signal(signal.SIGTERM,stop)
deadline=time.monotonic()+8
while not (off.has_connections() and (mode==['clear'] or (on.has_connections() and stamp is not None))):
    if time.monotonic()>deadline:
        sys.exit('未连接 default 世界的时钟或力矩插件，请检查仿真。')
    time.sleep(.05)
if mode==['clear']:
    clear()
    sys.exit()
try:
    for i in range(2 if mode==['pair'] else 1):
        if i:
            print('等待 13 仿真秒，回车取消第二次',flush=True)
            wait(13)
        try:
            print(f'{stamp:.3f} s 施加 0.03 N·m，回车提前撤除',flush=True)
            if not on.publish(msg):
                raise RuntimeError('publish failed')
            wait(2)
        finally:
            print(f'{stamp:.3f} s',flush=True)
            clear()
except KeyboardInterrupt:
    print('试验已中断')
