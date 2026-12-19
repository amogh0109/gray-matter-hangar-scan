"""Health sampling strictly against numeric loopback. Never follows redirects."""
import argparse
import datetime as dt
from http.client import HTTPConnection
import json
from pathlib import Path
import time


def probe(port,path,host):
    client=HTTPConnection("127.0.0.1",port,timeout=5)
    try:
        client.request("GET",path,headers={"Host":host} if host else {})
        with client.getresponse() as response:
            return [response.status,json.loads(response.read(2048))["state"]]
    except (OSError,ValueError,KeyError):
        return [0,"unavailable"]
    finally:
        client.close()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port",type=int,default=5188)
    p.add_argument("--host",help="Exact proxy Host header for loopback tests")
    p.add_argument("--hours",type=float,default=144)
    args=p.parse_args()
    if not 0<=args.hours<=744:
        p.error("Use 0 for a single sample, up to 744 hours")
    root=Path(__file__).resolve().parents[2]/".rebuild-runs"
    root.mkdir(exist_ok=True)
    deadline=time.monotonic()+args.hours*3600
    while True:
        row={"utc":dt.datetime.now(dt.timezone.utc).isoformat(),
             "health":probe(args.port,"/healthz",args.host),
             "admission":probe(args.port,"/readyz",args.host)}
        text=json.dumps(row)
        with (root/"service-health.jsonl").open("a",encoding="utf8") as stream:
            stream.write(text+"\n")
        print(text,flush=True)
        left=deadline-time.monotonic()
        if left<=0:
            break
        time.sleep(min(left,60))


if __name__=="__main__":
    main()
