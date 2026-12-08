"""MORAI 시뮬레이터의 'ROS' 통신(rosbridge websocket)을 받는 최소 서버.

시뮬레이터의 Cmd Control 이 ROS(127.0.0.1:9090) 방식이라 여기로 접속해 제어 토픽을 구독한다.
"""
import asyncio
import json
import threading

import tornado.web
import tornado.websocket


class _Socket(tornado.websocket.WebSocketHandler):
    def initialize(self, link):
        self.link = link
        self.topics = set()

    def check_origin(self, origin):
        return True

    def open(self):
        self.link.clients.add(self)

    def on_message(self, message):
        try:
            data = json.loads(message)
        except (ValueError, UnicodeDecodeError):
            return
        op, topic = data.get('op'), data.get('topic')
        if op == 'subscribe':
            self.topics.add(topic)
            self.link.log(f"시뮬레이터가 구독: {topic} ({data.get('type')})")
        elif op == 'unsubscribe':
            self.topics.discard(topic)

    def on_close(self):
        self.link.clients.discard(self)


class SimLink:
    def __init__(self, port=9090, log=print):
        self.log = log
        self.clients = set()
        self.loop = None
        ready = threading.Event()
        error = []

        def serve():
            asyncio.set_event_loop(asyncio.new_event_loop())

            async def main():
                try:
                    app = tornado.web.Application([(r'.*', _Socket, {'link': self})])
                    app.listen(port, address='127.0.0.1')    # 이 컴퓨터에서만 접속 가능
                    self.loop = asyncio.get_running_loop()
                except OSError as e:
                    error.append(e)
                    ready.set()
                    return
                ready.set()
                await asyncio.Event().wait()

            asyncio.get_event_loop().run_until_complete(main())

        threading.Thread(target=serve, daemon=True).start()
        ready.wait(5)
        if error:
            raise error[0]

    def subscribers(self, topic):
        return sum(topic in c.topics for c in list(self.clients))

    def publish(self, topic, msg):
        text = json.dumps({'op': 'publish', 'topic': topic, 'msg': msg})

        def send():
            for c in list(self.clients):
                if topic in c.topics:
                    try:
                        c.write_message(text)
                    except tornado.websocket.WebSocketClosedError:
                        self.clients.discard(c)

        self.loop.call_soon_threadsafe(send)
