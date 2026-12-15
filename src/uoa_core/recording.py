"""Bounded producer queue and fail-visible JSONL recording."""
import json
import queue
import threading


def json_safe(value):
    import math
    if isinstance(value,float) and not math.isfinite(value):
        return {'nonfinite':repr(value)}
    if isinstance(value,dict):
        return {k:json_safe(v) for k,v in value.items()}
    if isinstance(value,(tuple,list)):
        return [json_safe(v) for v in value]
    return value


def json_restore(value):
    if isinstance(value,dict):
        if set(value)=={'nonfinite'}:
            return float(value['nonfinite'])
        return {k:json_restore(v) for k,v in value.items()}
    if isinstance(value,list):
        return [json_restore(v) for v in value]
    return value


class InputQueue:
    def __init__(self,capacity):
        self.capacity=capacity
        self.items=[]
        self.dropped=0
        self.lock=threading.Lock()

    def put(self,item):
        with self.lock:
            if len(self.items)>=self.capacity:
                self.dropped+=1
                return False
            self.items.append(item)
            return True

    def drain(self):
        with self.lock:
            items,self.items=self.items,[]
            dropped,self.dropped=self.dropped,0
        return items,dropped


class Recorder:
    def __init__(self,path,header,capacity,opener=open):
        self.error=None
        self.written=0
        self.dropped=0
        self.queue=queue.Queue(capacity)
        self.stop=threading.Event()
        self.thread=None
        try:
            self.stream=opener(path,'x',encoding='utf-8')
            self.stream.write(json.dumps(json_safe(header),allow_nan=False)+'\n')
            self.stream.flush()
        except (OSError,ValueError) as exc:
            self.error=str(exc)
            if hasattr(self,'stream'):
                self.stream.close()
            return
        self.thread=threading.Thread(target=self._run,daemon=True)
        self.thread.start()

    def submit(self,row):
        if self.error or self.stop.is_set():
            return False
        try:
            self.queue.put_nowait(row)
            return True
        except queue.Full:
            self.dropped+=1
            return False

    def _run(self):
        try:
            while not self.stop.is_set() or not self.queue.empty():
                try:
                    row=self.queue.get(timeout=.1)
                except queue.Empty:
                    continue
                self.stream.write(json.dumps(json_safe(row),allow_nan=False,separators=(',',':'))+'\n')
                self.stream.flush()
                self.written+=1
            self.stream.write(json.dumps(dict(footer=True,complete=self.dropped==0,records=self.written,dropped=self.dropped))+'\n')
            self.stream.flush()
        except (OSError,TypeError,ValueError) as exc:
            self.error=str(exc)
        finally:
            try:
                self.stream.close()
            except OSError as exc:
                self.error=str(exc)

    def close(self):
        self.stop.set()
        if self.thread:
            self.thread.join(timeout=5)
            if self.thread.is_alive():
                self.error='RECORDING_SHUTDOWN_TIMEOUT'
