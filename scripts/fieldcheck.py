"""Read-only regional PBF check by default; no HTTP, credentials or private output."""
import argparse,json,math,resource,sqlite3,sys,time
from contextlib import closing
from pathlib import Path
from tempfile import TemporaryDirectory
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from custom_components.meetup.pbf import PBFIndex
from custom_components.meetup.tiles import TileDisk,TileProvider
from custom_components.meetup.prepared import PreparedDisk
from custom_components.meetup.csr_graph import compile_network
from custom_components.meetup.tile_grid import point_tile,tile_bbox

REASONS={'incomplete_extract','incomplete_restriction_members','PBF index unavailable','outside PBF coverage','PBF index pending'}


def check(index,points,outside=None,build=False):
    report={'index_ready_before':index.ready(),'index_build_seconds':None,'tiles':[]}
    if not report['index_ready_before'] and build:
        start=time.perf_counter();index.build();report['index_build_seconds']=time.perf_counter()-start
    report['index_ready']=index.ready()
    if not report['index_ready']:return report,False
    report['index_bytes']=index.index.stat().st_size
    with closing(sqlite3.connect(f'{index.index.resolve().as_uri()}?mode=ro',uri=True)) as db:
        report['missing_reference_ways']=db.execute('select count(*) from incomplete').fetchone()[0]
    keys=list(dict.fromkeys(point_tile(p) for p in points))
    ok=True
    with TemporaryDirectory(prefix='meetup-field-') as tmp:
        root=Path(tmp);provider=TileProvider(TileDisk(root),pbf=index)
        records={}
        for i,key in enumerate(keys,1):
            row={'sample':i,'covered':index.covers(tile_bbox(key))}
            if row['covered']:
                try:
                    start=time.perf_counter();elements=tuple(index.tile(tile_bbox(key),build=False))
                    row['tile_seconds']=time.perf_counter()-start;row['elements']=len(elements)
                    if elements:
                        record=provider.get(key,cache_only=True);assert record is not None and record.source=='pbf'
                        records[key]=record
                        start=time.perf_counter();assert provider.get(key,cache_only=True)==record
                        row['cache_read_seconds']=time.perf_counter()-start
                    else:row['reason']='empty_tile';ok=False
                except ValueError as exc:
                    row['reason']=str(exc) if str(exc) in REASONS else 'tile_rejected';ok=False
            else:row['reason']='outside PBF coverage';ok=False
            report['tiles'].append(row)
        if records:
            start=time.perf_counter();n=compile_network(x for _,r in sorted(records.items()) for x in r.elements)
            report['csr_build_seconds']=time.perf_counter()-start
            report['car_arcs']=len(n.car.arc_edge);report['walk_edges']=len(n.walk.edge_u);report['clean']=n.clean
            prepared=PreparedDisk(root);start=time.perf_counter();prepared.save(records,n)
            report['prepared_save_seconds']=time.perf_counter()-start
            start=time.perf_counter();restored=prepared.load(records)
            report['prepared_restore_seconds']=time.perf_counter()-start
            report['prepared_bytes']=prepared.path.stat().st_size
            report['prepared_matches']=restored is not None and restored.car.arc_base_time==n.car.arc_base_time and restored.walk.edge_len==n.walk.edge_len
            ok=ok and report['prepared_matches'] and bool(report['car_arcs'] or report['walk_edges'])
        else:ok=False
        if outside is not None:
            key=point_tile(outside);report['outside_coverage_rejected']=not index.covers(tile_bbox(key)) and provider.get(key,cache_only=True) is None
            # Verify provider dispatch, not a live Overpass request.
            class OfflineFallback:
                calls=0
                def tile(self,*args,**kwargs):self.calls+=1;return []
            fallback=OfflineFallback()
            if report['outside_coverage_rejected']:
                provider.overpass=fallback;record=provider.get(key)
                report['outside_fallback_dispatch']=fallback.calls==1 and record.source=='overpass'
            else:report['outside_fallback_dispatch']=False
            ok=ok and report['outside_fallback_dispatch']
    report['peak_rss_kib']=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
    return report,bool(ok)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--pbf',type=Path,required=True);p.add_argument('--index',type=Path,required=True)
    p.add_argument('--coverage',type=Path);p.add_argument('--point',type=float,nargs=2,action='append',required=True)
    p.add_argument('--outside',type=float,nargs=2);p.add_argument('--build-index',action='store_true',help='Explicitly allow index creation/rebuild. Use a separate index, not a running HA index.')
    args=p.parse_args()
    if len(args.point)>8 or any(not all(map(math.isfinite,q)) or not -85<=q[0]<=85 or not -180<=q[1]<=180 for q in args.point+([args.outside] if args.outside else [])):
        p.error('supply 1–8 valid sample points')
    try:
        idx=PBFIndex(args.pbf,args.index,args.coverage)
        report,ok=check(idx,args.point,args.outside,args.build_index)
    except Exception as exc:
        report={'error_type':type(exc).__name__};ok=False
    print(json.dumps(report,indent=2,allow_nan=False))
    return 0 if ok else 1


if __name__=='__main__':sys.exit(main())
