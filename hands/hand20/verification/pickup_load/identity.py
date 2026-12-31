"""Check the real histories shared by the original pickup and release branches."""
from hashlib import sha256
import json
import os
from pathlib import Path
import numpy as np

OUT=Path(os.environ.get('R120_OUT',Path(__file__).resolve().parents[3]/'proof'))
FIELDS=('t','q','controls','wrist','center','rotation','supported','normal')


def sha(path):
    return sha256(path.read_bytes()).hexdigest()


def compare(a,b,n):
    for k in FIELDS:
        if not np.array_equal(a[k][:n],b[k][:n]) or min(len(a[k]),len(b[k]))<n:
            raise ValueError('prefix changed in '+k)


def verify():
    model=json.loads((OUT/'model.json').read_text())
    result=dict(manifest_sha256=model['manifest_sha256'],wire_stamp=model['wire_stamp'],
          compared_arrays=FIELDS,identical_prefixes={},sha256={})
    def path(folder,key):
        name=folder+'/'+key+'.npz'
        p=OUT/name
        result['sha256'][name]=sha(p)
        return p
    for name in ('fit_stop_95','fit_stop_105','fit_strip_32','fit_strip_40'):
        key=name+'_nominal'
        with np.load(path('traces',key)) as a, np.load(path('paths_data',key)) as b, np.load(path('paths_data',name+'_release')) as d:
            n=len(a['t'])
            k=int(np.flatnonzero(np.any(a['controls']!=d['controls'],axis=1))[0])
            if (n,len(b['t']),len(d['t']),k)!=(4550,7050,4550,3301):
                raise ValueError('unexpected duration or release trigger')
            compare(a,b,n)
            compare(a,d,k)
            if not np.array_equal(a['q_final'],b['q'][n]):
                raise ValueError('changed joint state on first lowering step')
            row=dict(held_prefix_steps=n,shared_drop_steps=k,first_changed_drop_command_s=float(d['t'][k]),
                 joint_state_at_lower_start_unchanged=True)
            if name.startswith('fit_strip'):
                with np.load(path('settled_data',key)) as obs:
                    compare(b,obs,len(b['t']))
                    row['passive_observation_shared_steps']=len(b['t'])
            result['identical_prefixes'][name]=row
    with np.load(path('paths_data','fit_strip_32_half_step')) as b, np.load(path('settled_data','fit_strip_32_half_step')) as obs:
        compare(b,obs,len(b['t']))
        result['passive_observation_shared_half_steps']=len(b['t'])
    print('Unchanged pickups, native drops and passive continuations verified for',list(result['identical_prefixes']))
    (OUT/'identity.json').write_text(json.dumps(result,indent=2)+'\n')


if __name__=='__main__':
    verify()
