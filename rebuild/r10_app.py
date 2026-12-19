"""R10 Pygame view of the same augmented acquisition produced by the runner."""
import argparse
from pathlib import Path
from .r09_app import desktop

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('out',type=Path)
    p.add_argument('--smoke',action='store_true')
    a=p.parse_args()
    desktop(a.out/'motion',a.smoke,fixed_folder=a.out/'fixed')
