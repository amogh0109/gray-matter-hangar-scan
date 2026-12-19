"""Pygame playback, or a new STL through the exact same R08 worker as web."""
import argparse
from pathlib import Path
from .r08_replay import Replay, pg, SIZE


def desktop(job,smoke=False):
    pg.display.init()
    try:
        flags=pg.HIDDEN if smoke else pg.RESIZABLE
        screen=pg.display.set_mode((1176,686),flags)
        pg.display.set_caption('Release 08 · Engineering trial · Space to pause, E for exposure, arrows for time / speed')
        with Replay(job/'combined/motion.json',job/'mission.npz') as viewer:
            clock=pg.time.Clock()
            viewer.playhead=viewer.key_time()
            viewer.playing=False
            while True:
                elapsed=min(.5,clock.tick(20)/1000)
                events=pg.event.get()
                dest=pg.Rect((0,0),SIZE).fit(screen.get_rect())
                for e in events:
                    if e.type==pg.QUIT or (e.type==pg.KEYDOWN and e.key==pg.K_ESCAPE):
                        return
                    if e.type==pg.MOUSEBUTTONDOWN:
                        e.pos=tuple((p-a)*b/max(1,c) for p,a,b,c in zip(e.pos,dest.topleft,SIZE,dest.size))
                if smoke:
                    events.append(pg.event.Event(pg.KEYDOWN,key=pg.K_e))
                frame=viewer.update(elapsed,events)
                screen.fill((10,20,31))
                screen.blit(pg.transform.smoothscale(frame,dest.size),dest)
                pg.display.flip()
                if smoke:
                    print('Pygame window and frame checked',frame.get_size(),viewer.playhead)
                    return
                if not viewer.playing:
                    pg.time.wait(60)
    finally:
        pg.display.quit()


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('job',type=Path)
    parser.add_argument('--source',type=Path,help='New acquisition, requires unused job folder')
    parser.add_argument('--smoke',action='store_true',help='Hidden one-frame display and seek test')
    a=parser.parse_args()
    if a.source:
        from .r08_runner import run
        run(a.source,a.job)
    desktop(a.job,a.smoke)
