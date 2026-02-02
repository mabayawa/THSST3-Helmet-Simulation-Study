import asyncio
import websockets


async def test():
    uri = "ws://localhost:8765"
    async with websockets.connect(uri) as ws:
        print("Connected to WebSocket")
        while True:
            msg = await ws.recv()
            print("Received:", msg)


asyncio.run(test())
