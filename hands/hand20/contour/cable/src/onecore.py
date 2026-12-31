"""Run a script on one core: caps the OpenCascade pool that CadQuery booleans use, and kills the job at a time limit."""
import os, runpy, signal, sys, time


def cap():
    from OCP.OSD import OSD_Parallel, OSD_ThreadPool
    OSD_Parallel.SetUseOcctThreads_s(True)              # not TBB
    OSD_ThreadPool.DefaultPool_s(1).Init(1)
    from OCP.BOPAlgo import BOPAlgo_Options
    BOPAlgo_Options.SetParallelMode_s(False)
    import cadquery.occ_impl.shapes as S                # CadQuery asks for parallel booleans itself
    for n in ('BRepAlgoAPI_Fuse', 'BRepAlgoAPI_Cut', 'BRepAlgoAPI_Common', 'BRepAlgoAPI_Splitter', 'BRepAlgoAPI_Section'):
        c = getattr(S, n, None)
        if c is not None: setattr(S, n, type(n, (c,), {'SetRunParallel': lambda self, _f, c=c: c.SetRunParallel(self, False)}))


if __name__ == '__main__':
    limit = int(sys.argv[1]); sys.argv = sys.argv[2:]
    signal.signal(signal.SIGALRM, lambda *_: (print(f'TIME LIMIT {limit} s', file=sys.stderr), os._exit(124))); signal.alarm(limit)
    cap(); w, c = time.time(), time.process_time()
    try: runpy.run_path(sys.argv[0], run_name='__main__')
    finally:
        w, c = time.time() - w, time.process_time() - c
        print(f'[onecore] wall {w:.1f} s, cpu {c:.1f} s, ratio {c/max(w, 1e-9):.2f}', file=sys.stderr)
