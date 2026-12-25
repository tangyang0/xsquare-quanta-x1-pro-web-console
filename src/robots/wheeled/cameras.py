import threading
import time


class CameraFeed:
    def __init__(self,sdk,key):
        self.sdk=sdk;self.key=key;self.condition=threading.Condition();self.jpeg=None;self.serial=0
        self.age=None;self.error=None;self.call=None;self.stop=threading.Event();self.thread=None;self.viewers=0

    def run(self):
        while True:
            with self.condition:
                if self.stop.is_set() or not self.viewers:
                    self.thread = None
                    self.condition.notify_all()
                    return
            call = None
            try:
                call=self.sdk.stream(self.key)
                with self.condition:
                    self.call=call
                    if self.stop.is_set() or not self.viewers:
                        continue
                for frame in call:
                    if self.stop.is_set() or not self.viewers:break
                    data=bytes(frame.data)
                    if not data.startswith(b'\xff\xd8'):continue
                    with self.condition:
                        self.jpeg=data;self.serial+=1;self.age=time.time();self.error=None;self.condition.notify_all()
            except Exception as e:
                self.error=str(e)[:200];self.stop.wait(.5)
            finally:
                if call:call.cancel()
                with self.condition:
                    self.call=None

    def frames(self):
        with self.condition:
            self.viewers+=1
            if not self.thread or not self.thread.is_alive():
                self.thread=threading.Thread(target=self.run,daemon=True);self.thread.start()
        previous=-1
        try:
            while not self.stop.is_set():
                with self.condition:
                    self.condition.wait_for(lambda:self.serial!=previous or self.stop.is_set(),timeout=2)
                    data=self.jpeg;previous=self.serial
                    fresh=self.age and time.time()-self.age<2
                if data and fresh:
                    yield b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '+str(len(data)).encode()+b'\r\n\r\n'+data+b'\r\n'
                else:
                    yield b''  # Let HTTP disconnect cancellation close an unavailable feed.
                self.stop.wait(.12)
        finally:
            with self.condition:
                self.viewers-=1
                if not self.viewers and self.call:self.call.cancel()

    def close(self):
        self.stop.set()
        with self.condition:
            if self.call:self.call.cancel()
            thread=self.thread
            self.condition.notify_all()
        if thread:thread.join(timeout=2)
