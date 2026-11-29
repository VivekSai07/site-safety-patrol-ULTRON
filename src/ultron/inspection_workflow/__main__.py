"""Component inspection: prepare evidence, freeze requests, run bounded API jobs, compare results."""
import argparse
from datetime import date
import json
from pathlib import Path

from ..assessment_live import DashboardClient, load_settings
from .evaluation import compare, label_template
from .requests import apply_review, freeze_plan
from .runner import run_workflow


def save_new(path, value):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
    with path.open('x') as stream:json.dump(value,stream,indent=2,ensure_ascii=False,allow_nan=False)


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    commands=parser.add_subparsers(dest='command',required=True)
    prepare=commands.add_parser('prepare',help='Rank full-rate RGB frames near reviewed viewpoints, then export native-size crops')
    prepare.add_argument('--database',type=Path,required=True);prepare.add_argument('--catalog',type=Path,required=True)
    prepare.add_argument('--out',type=Path,required=True);prepare.add_argument('--window',type=float,default=.4)
    prepare.add_argument('--crop-margin',type=float,default=.2,help='Context kept around each reviewed region, as a fraction of its size')
    prepare.add_argument('--crop-side',type=int,default=800,help='Enlarge small crops towards this many pixels squared; 0 keeps native pixels')
    prepare.add_argument('--max-upscale',type=float,default=6)
    freeze=commands.add_parser('freeze',help='Bind reviewed evidence, routing, model and prompt/schema contracts')
    freeze.add_argument('evidence',type=Path);freeze.add_argument('--out',type=Path,required=True)
    freeze.add_argument('--mission',required=True);freeze.add_argument('--model')
    freeze.add_argument('--review',type=Path,help='JSON by asset ID: reviewed, review_source, confirmed_profile, human_master_data')
    freeze.add_argument('--date',default=date.today().isoformat());freeze.add_argument('--effort',choices=['low','medium','high'],default='low')
    run=commands.add_parser('run',help='Dry run by default; --send permits bounded paid API calls')
    run.add_argument('plan',type=Path);run.add_argument('--out',type=Path,required=True)
    run.add_argument('--asset',action='append');run.add_argument('--max-paid-calls',type=int,default=9)
    run.add_argument('--send',action='store_true');run.add_argument('--dashboard-url')
    evaluate=commands.add_parser('compare');evaluate.add_argument('--baseline',type=Path,required=True)
    evaluate.add_argument('--candidate',type=Path,required=True);evaluate.add_argument('--labels',type=Path)
    evaluate.add_argument('--out',type=Path,required=True)
    args=parser.parse_args(argv)
    try:
        if args.command=='prepare':
            from .evidence import prepare_recording
            result=prepare_recording(args.database,args.catalog,args.out,window_s=args.window,crop_margin=args.crop_margin,
                                     crop_side=args.crop_side or None,max_upscale=args.max_upscale)
            print(json.dumps({'assets':len(result['assets']),'output':str(args.out),'review_required':True}));return
        if args.command=='freeze':
            evidence=json.loads(args.evidence.read_text())
            if args.review:evidence=apply_review(evidence,json.loads(args.review.read_text()))
            plan=freeze_plan(evidence,args.evidence.parent,mission_id=args.mission,model=args.model or load_settings()['model'],inspection_date=args.date,effort=args.effort)
            if args.out.resolve().parent!=args.evidence.resolve().parent:
                raise ValueError('Frozen plan must be beside evidence.json so image paths stay confined')
            save_new(args.out,plan)
            for asset in plan['assets']:
                # A second plan over the same evidence (other effort, confirmed profile) keeps labels already started.
                template=args.out.parent/(asset['asset_id']+'-human-labels.json')
                if not template.exists():save_new(template,label_template(asset['asset_id']))
            print(json.dumps({'bundle_id':plan['bundle_id'],'assets':len(plan['assets']),'send':False}));return
        if args.command=='run':
            report=run_workflow(args.plan,args.out,send=args.send,max_paid_calls=args.max_paid_calls,asset_ids=args.asset,
                                dashboard=DashboardClient(args.dashboard_url) if args.dashboard_url and args.send else None)
            print(json.dumps(report,indent=2));return
        labels=json.loads(args.labels.read_text()) if args.labels else None
        result=compare(json.loads(args.baseline.read_text()),json.loads(args.candidate.read_text()),labels)
        save_new(args.out,result);print(json.dumps({k:v for k,v in result.items() if k!='rows'},indent=2))
    except (ValueError,OSError,RuntimeError) as error:
        parser.exit(2,f'{type(error).__name__}: {error}\n')


if __name__=='__main__':main()
