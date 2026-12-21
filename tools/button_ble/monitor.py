"""JDY-23 V2.1 bench observer. Emits JSON lines only, no motion commands."""
import argparse
import asyncio
import json
import time
from dataclasses import dataclass


def uuid(code):
    return f'0000{code}-0000-1000-8000-00805f9b34fb'


NOTIFY, QUERY = uuid('ffe1'), uuid('ffe2')
REQUEST = bytes.fromhex('e7a1')
HINT = bytes.fromhex('fc01010001')
DEADLINE = .35
PERIOD = .05


def decode(raw):
    if raw == HINT:
        return None  # Both EINTs have the same example in manual section 6.4.
    if len(raw) != 10 or raw[:2] != b'\xe7\xa2' or any(x>1 for x in raw[2:]):
        raise ValueError('BAD_FRAME')
    return tuple(raw[3:5])  # PWRC is byte 2. EINT1=NC, EINT2=NO.


@dataclass
class Monitor:
    stable: object = None
    pending: object = None
    last: object = None
    count: int = 0

    def sample(self, pair, now):
        if self.last is not None and (now-self.last > DEADLINE or now < self.last):
            raise ValueError('STALE')
        self.last = now
        if pair not in ((0,1),(1,0)):
            raise ValueError('INVALID_CONTACT')
        if self.stable is None and pair != (0,1):
            raise ValueError('NOT_RELEASED')
        if self.pending != pair:
            self.pending, self.count = pair, 1
        else:
            self.count += 1
        if self.count < 2 or pair == self.stable:
            return 'SAMPLE'
        initial = self.stable is None
        self.stable = pair
        if initial:
            return 'READY'
        return 'TOOL_TRIGGERED' if pair == (1,0) else 'TOOL_RELEASED'


def log(event, **fields):
    print(json.dumps(dict(host_ms=time.monotonic_ns()//1000000,event=event,**fields)),flush=True)


async def observe(client, queue, emit=log, limit=None):
    prop = client.services.get_characteristic(QUERY)
    if not prop or not {'write','write-without-response'}.intersection(prop.properties):
        raise ValueError('NO_FFE2_WRITE')
    response = 'write' in prop.properties
    m = Monitor()
    loop = asyncio.get_running_loop()
    async def sample_once():
        sent = loop.time()
        await client.write_gatt_char(QUERY,REQUEST,response=response)
        while True:
            at,raw = await queue.get()
            if raw is None:
                raise ValueError('DISCONNECTED')
            pair = decode(raw)
            if pair is None:
                emit('EDGE_HINT',hex=raw.hex())
                continue
            if at < sent or loop.time()-at > DEADLINE:
                raise ValueError('UNEXPECTED_REPLY')
            event=m.sample(pair,at)
            emit(event,hex=raw.hex(),nc=pair[0],no=pair[1])
            return
    n=0
    while limit is None or n < limit:
        started=loop.time()
        await asyncio.wait_for(sample_once(),DEADLINE)
        n+=1
        await asyncio.sleep(max(0,PERIOD-(loop.time()-started)))


async def run(address):
    from bleak import BleakClient, BleakScanner
    if not address:
        for d in await BleakScanner.discover(timeout=6):
            if 'JDY' in (d.name or '').upper():
                log('DEVICE',name=d.name,address=d.address)
        return
    loop=asyncio.get_running_loop()
    q=asyncio.Queue()
    def push(raw):
        q.put_nowait((loop.time(),raw))
    async with BleakClient(address,disconnected_callback=lambda _:push(None)) as client:
        await client.start_notify(NOTIFY,lambda _,raw:push(bytes(raw)))
        await observe(client,q)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('address',nargs='?',help='address or Mac UUID, omit to list nearby JDY devices')
    try:
        asyncio.run(run(parser.parse_args().address))
    except KeyboardInterrupt:
        log('END')
    except Exception as exc:
        log('FAULT',reason=str(exc) or type(exc).__name__)
        raise SystemExit(1)
