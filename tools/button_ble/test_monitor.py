import asyncio
import unittest
from types import SimpleNamespace
from monitor import decode, Monitor, observe, REQUEST, QUERY, HINT


def data(nc,no):
    return bytes([231,162,1,nc,no,1,1,1,1,1])


class Tests(unittest.IsolatedAsyncioTestCase):
    def test_frames(self):
        self.assertEqual(decode(data(0,1)),(0,1))
        self.assertEqual(decode(data(1,0)),(1,0))
        self.assertIsNone(decode(HINT))
        for raw in (b'',b'\x00'*10,data(2,1),data(0,1)[:-1]):
            self.assertRaisesRegex(ValueError,'BAD_FRAME',decode,raw)

    def test_bounce(self):
        m=Monitor()
        events=[m.sample((v,1-v),i*.05) for i,v in enumerate([0,0,1,0,1,1,1,0,0])]
        self.assertEqual([e for e in events if e!='SAMPLE'],['READY','TOOL_TRIGGERED','TOOL_RELEASED'])

    def test_faults(self):
        for bad,reason in [((0,0),'INVALID_CONTACT'),((1,1),'INVALID_CONTACT'),((1,0),'NOT_RELEASED')]:
            self.assertRaisesRegex(ValueError,reason,Monitor().sample,bad,0)
        m=Monitor()
        m.sample((0,1),0)
        self.assertRaisesRegex(ValueError,'STALE',m.sample,(0,1),.4)

    async def exercise(self,frames,limit):
        q=asyncio.Queue()
        events=[]
        async def write(k,v,response):
            self.assertEqual((k,v,response),(QUERY,REQUEST,True))
            for r in frames.pop(0):
                q.put_nowait((asyncio.get_running_loop().time(),r))
        svc=SimpleNamespace(get_characteristic=lambda _:SimpleNamespace(properties=['write']))
        fake=SimpleNamespace(write_gatt_char=write,services=svc)
        await observe(fake,q,lambda e,**kw:events.append(e),limit)
        return events

    async def test_link(self):
        a,b=data(0,1),data(1,0)
        events=await self.exercise([[a],[a],[HINT,b],[b],[a],[a]],6)
        self.assertEqual(events,['SAMPLE','READY','EDGE_HINT','SAMPLE','TOOL_TRIGGERED','SAMPLE','TOOL_RELEASED'])

    async def test_disconnect(self):
        with self.assertRaisesRegex(ValueError,'DISCONNECTED'):
            await self.exercise([[None]],1)

    async def test_timeout(self):
        with self.assertRaises(asyncio.TimeoutError):
            await self.exercise([[HINT]],1)

    async def test_old(self):
        a=data(0,1)
        with self.assertRaisesRegex(ValueError,'UNEXPECTED_REPLY'):
            await self.exercise([[a,a],[]],2)
