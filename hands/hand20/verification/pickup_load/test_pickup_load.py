"""Read-only tests for delivered evidence. Requires only Python standard library."""
import csv
import hashlib
import json
import os
from pathlib import Path
import unittest

HERE=Path(__file__).resolve().parent
OUT=Path(os.environ.get('R120_OUT',HERE.parents[2]/'proof'))
PRIOR=OUT/'preliminary'
BANK='0ba8aacb2a20a409'
GID='05953e067ed0c01603e18401624ce82c737734d52a6dfa555577b779a32854e1'
PROD=(OUT/'model.json').is_file()


def read(p):
    return json.loads(p.read_text())


def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def verify_family(test,base,prefix,grams):
    rows=[read(base/'screen'/f'{prefix}_{g}_nominal.json') for g in grams]
    for field in ('controls_sha256','shape_sha256','friction','dt_s'):
        test.assertEqual(len({r[field] for r in rows}),1,field)
    spec=None
    for r,g in zip(rows,grams):
        d=r['spec']
        tr=d.get('oblique',d)['trial']
        test.assertEqual(tr.pop('mass_g'),g)
        test.assertEqual(tr['geometry_id'],GID)
        test.assertEqual(r['score']['mass_g'],g)
        test.assertEqual(r['friction'],.25)
        test.assertEqual(r['dt_s'],.001)
        test.assertEqual(r['actual_contact_mu'],[.25])
        if spec is None:
            spec=d
        test.assertEqual(spec,d)
        for x,y in zip(r['object_inertia_kg_m2'],rows[0]['object_inertia_kg_m2']):
            test.assertAlmostEqual(x/y,g/grams[0],places=7)


class Evidence(unittest.TestCase):
    def test_source(self):
        s=read(OUT/'frozen.json')
        self.assertEqual(s['geometry_id'],GID)
        self.assertEqual(s['wire_stamp'],BANK)
        self.assertEqual(s['canonical_profile'],'f73037e5c20567623caaef7aa307417fd6bacef3d74b0de211ba2c0d6f29072e')
        self.assertEqual(s['source_sha256']['slim/architecture/motion_guard.py'],
             '0a9e0f6aac6856543f4c18e55f61b19af8159496b2817dd258590d6cd22af7a9')
        self.assertEqual(s['assumptions']['servo']['torque_cap_Nm'],.21)
        self.assertEqual(len(s['joints']),20)
        self.assertEqual(digest(OUT/'native.sha256'),digest(HERE/'native.sha256'))
        native={name:h for h,name in (x.split('  ',1) for x in (OUT/'native.sha256').read_text().splitlines())}
        self.assertEqual(len(native),33)
        self.assertEqual(native['tools/working_hand/motion_allowlist.json'],
            '51c9f62bbb9c1e419bc4cd48a70728741cf1418ca8ad4c6d9f268b279426f099')
        self.assertEqual(native['tools/working_hand/motion_inventory.json'],
            '71d07a1f01666f4a07bf4c2ec65be07531f3fcea36b0f6877e2bbfc4969b4d00')
        for name,h in s['source_sha256'].items():
            self.assertEqual(native[name],h)


    def test_single_spread_adjustment(self):
        d=read(HERE/'fit_wrapstop.json')
        c=read(HERE/'fit_strip.json')
        d['name']=c['name']
        for stage in ('pre','grip'):
            d['trial'][stage][2][0]=round(d['trial'][stage][2][0]-.5,6)
        self.assertEqual(d,c)
        self.assertEqual(c['tilt_x_deg'],10.)
        self.assertEqual(c['trial']['size_mm'],[20,72])

    @unittest.skipUnless(PRIOR.is_dir(),'archive not included in an independent rerun')
    def test_archive(self):
        self.assertNotEqual(read(PRIOR/'model_final.json')['wire_stamp'],BANK)
        self.assertEqual(read(PRIOR/'full/block-11_32_nominal.json')['original_row_mismatches'],[])
        verify_family(self,PRIOR,'fit_wrapstop',[32,40,50,75,95,125,150,200,250,300,400,500])
        verify_family(self,PRIOR,'fit_stop',[32,50,75,95,105,115,125])
        for g in [32,40]:
            failed=read(PRIOR/'paths'/f'fit_wrapstop_{g}_nominal.json')['checks']['achieved']['report']
            self.assertFalse(failed['accepted'])
            self.assertIn('strip gap',str(failed['reasons']))
        for name,row in read(PRIOR/'trace_index.json')['files'].items():
            if row['included']:
                self.assertEqual(digest(PRIOR/name),row['sha256'])
        for f in (OUT/'mapped_prior'/'screen').glob('*.json'):
            row=read(f)
            self.assertEqual(row['bank'],BANK)
            self.assertTrue(row['prior_motion'])
            self.assertEqual(row['trace_sha256'],digest(PRIOR/'traces'/(f.stem+'.npz')))
        self.assertTrue(read(OUT/'mapped_prior/screen/fit_wrapstop_32_nominal.json')['warnings'])
        self.assertFalse(read(OUT/'mapped_prior/screen/fit_strip_32_nominal.json')['warnings'])
        for name,passed in [('fit_wrapstop',False),('fit_strip',True)]:
            row=read(OUT/'mapped_prior/screen'/(name+'_32_nominal.json'))
            self.assertEqual(row['strip']['ring-little']['mm']>=.50,passed)

    @unittest.skipUnless((OUT/'terminals.json').is_file(),'bare export audit not supplied')
    def test_terminal_policy(self):
        m=read(OUT/'terminals.json')
        self.assertEqual(m['wire_stamp'],BANK)
        self.assertEqual(m['guard_sha256'],read(OUT/'frozen.json')['source_sha256']['slim/architecture/motion_guard.py'])
        self.assertEqual(m['parts'],412)
        self.assertEqual(m['peers_per_part'],411)
        expected={'tap_thumb_cmc':{'loom_thumb_cmc','loom_thumb_mcp'},
                  'tap_thumb_mcp':{'loom_thumb_ip','loom_thumb_mcp'},
                  'loom_thumb_mcp':{'tap_thumb_cmc','tap_thumb_mcp'}}
        self.assertEqual(set(m['accounting']),set(expected))
        for name,r in m['accounting'].items():
            self.assertEqual(set(r['exempt']),expected[name])
            self.assertEqual(set(r['exempt'].values()),{'wire on its own terminal'})
            self.assertEqual(len(r['fixed'])+len(r['exempt'])+sum(r['one_joint'].values())+r['multiple_joints'],411)

    @unittest.skipUnless(PRIOR.is_dir(),'archive not included in independent replay')
    def test_real_bare_on_archived_motion(self):
        m=read(OUT/'terminals.json')
        d=read(OUT/'mapped_prior/reference_bounds.json')
        self.assertTrue(d['prior_motion'] and d['positive_all'])
        self.assertEqual(d['bare_sha256'],m['bare_manifest_sha256'])
        self.assertEqual(d['bare_step_sha256'],m['assembly_step_sha256'])
        self.assertEqual(d['targets'],m['targets'])
        self.assertEqual(len(d['reference_sha256']),55)
        self.assertEqual(set(d['results']),{'fit_stop_95_nominal','fit_stop_105_nominal',
            'fit_strip_32_nominal','fit_strip_40_nominal'})
        for k,r in d['results'].items():
            self.assertEqual(digest(PRIOR/'traces'/(k+'.npz')),r['trace_sha256'])
            self.assertEqual(r['sample_count'],183)
            self.assertEqual(set(r['parts']),set(d['reference_sha256']))
            self.assertEqual(r['parts']['loom_thumb_mcp']['triangles'],998274)
            for j in ('object_mm','table_mm'):
                self.assertGreater(r['minimum'][j][0],0)
                self.assertEqual(r['minimum'][j][0],min(x[j] for x in r['parts'].values()))
            w=read(OUT/'mapped_prior'/'screen'/(k+'.json'))
            self.assertEqual(w['wires'],100)
            self.assertTrue(w['meets_loom_margin_at_samples'])
            self.assertFalse(w['warnings'])

    @unittest.skipUnless(PROD,'production export pending')
    def test_working(self):
        model=read(OUT/'model.json')
        self.assertEqual(model['wire_stamp'],BANK)
        self.assertEqual(model['parents']['bare_manifest_sha256'],
               '39f877d91d82c3597da06eaa818b31114043b6e7f816878cc392f2ac2c1dd816')
        self.assertEqual([model[k] for k in ('meshes_verified','contact_solids','reference_count')],[416,361,55])
        self.assertEqual(read(OUT/'inputs.json'),read(HERE/'inputs.json'))
        self.assertEqual(model['manifest_sha256'],'270d2c5e621987aa3de8211b20be5b6f5e727e3a252e9521e6b09a69179d7f2d')
        self.assertEqual(model['parents']['plate_manifest_sha256'],'a74cb659f049cb3285a0efa7daf14679226228214810ba281d7ce270e9391e3f')
        self.assertEqual(model['parents']['sources_table_sha256'],'91e875ec94aee1024a30e0ce7b9d16ce7c6377da5a61e9a2f185c7c9fb9d2ab3')
        self.assertEqual(model['slabs'],851)
        self.assertEqual(model['proof']['altered'],0)
        self.assertEqual(model['proof']['removed'],0)
        self.assertEqual(model['proof']['identical_to_bare'],412)
        self.assertEqual(model['proof']['identical_to_plate'],4)

    @unittest.skipUnless(PROD,'production export pending')
    def test_ladders(self):
        verify_family(self,OUT,'fit_stop',[32,50,75,95,105,115,125])
        verify_family(self,OUT,'fit_strip',[32,40,50,95,125,150,200,250,300,400,500])
        for p in (OUT/'screen').glob('*.json'):
            r=read(p)
            self.assertEqual(r['wire_stamp'],BANK)
            self.assertEqual(r['manifest_sha256'],read(OUT/'model.json')['manifest_sha256'])
            self.assertLessEqual(r['score']['peak_torque_Nm'],.21)
            self.assertEqual(r['explicit_exclusions'],0)
            self.assertEqual(r['equalities'],0)
            self.assertTrue(r['free_object'])
            self.assertEqual(r['table_mu'],.65)
            self.assertEqual(r['gravity_m_s2'],[0.,0.,-9.81])
            for target in ('object','table'):
                x=r['collision_masks'][target]
                self.assertEqual(x['parts'],361)
                self.assertEqual(x['slabs'],read(OUT/'model.json')['slabs'])
                self.assertFalse(x['non_slab'])
            if r['actual_contact_mu']:
                self.assertEqual(r['actual_contact_mu'],[r['friction']])
            if r['dynamics_candidate']:
                self.assertTrue(r['score']['retained'])
                self.assertLess(r['score']['max_slip_mm'],5.)
                self.assertLess(r['score']['max_rotation_deg'],25.)
                self.assertFalse(r['forbidden'] or r['fixture_contacts'] or r['self_contacts'])
                self.assertLessEqual(r['max_cmc_deg'],60.)

    @unittest.skipUnless(PROD,'production export pending')
    def test_active_pinch(self):
        tap=read(OUT/'tap.json')
        self.assertEqual(tap['pose'],'pinch_index')
        for k in ('nominal','half_step'):
            row=tap['sim'][k]
            self.assertTrue(row['clean_release_ok'] and row['within_2N_target'])
            self.assertGreater(row['steady_hold_fn_N'],.02)
            self.assertEqual(row['forbidden_contact_count'],0)
        self.assertEqual(tap['sim']['open_only']['peak_intended_fn_N'],0.)
        self.assertEqual(tap['sim']['limp']['steady_hold_fn_N'],0.)
        self.assertEqual(tap['sim']['limp']['peak_torque_Nm'],0.)
        self.assertFalse(tap['sim']['limp']['thumb_cmc_reserve_ok'])
        self.assertGreater(tap['sim']['limp']['thumb_cmc_max_deg'],60.)
        self.assertEqual(tap['manifest_sha256'],read(OUT/'model.json')['manifest_sha256'])
        self.assertEqual(tap['wire_stamp'],BANK)

    @unittest.skipUnless(PROD,'production export pending')
    def test_native_parity(self):
        self.assertTrue(any((OUT/'full').glob('*.json')))
        for p in (OUT/'full').glob('*.json'):
            a=read(p)
            d=read(OUT/'screen'/p.name)
            self.assertEqual(a['manifest_sha256'],d['manifest_sha256'])
            self.assertEqual(a['wire_stamp'],BANK)
            self.assertEqual(a['spec'],d['spec'])
            self.assertEqual(a['settings'],d['settings'])
            self.assertEqual(a['result']['sim_retained'],d['score']['retained'])
            for k in ('max_slip_mm','max_rotation_deg','end_lift_mm','peak_torque_Nm','end_normal_N'):
                self.assertAlmostEqual(a['result'][k],d['score'][k],delta=.00006,msg=p.stem+' '+k)

    @unittest.skipUnless(PROD,'production export pending')
    def test_native_block_controls(self):
        for g,gap in [(95,-.485),(105,-.501)]:
            base=f'fit_stop_{g}'
            verdict=read(OUT/'controls'/(base+'.json'))
            self.assertEqual(verdict['manifest_sha256'],read(OUT/'model.json')['manifest_sha256'])
            self.assertEqual(verdict['wire_stamp'],BANK)
            self.assertTrue(verdict['pickup_controls_ok'])
            self.assertEqual(len(verdict['native_cases']),5)
            self.assertTrue(all(verdict['native_controls'].values()))
            self.assertTrue(all(verdict['extra_checks'].values()))
            def native(mode):
                return read(OUT/'full'/(base+'_'+mode+'.json'))['result']
            for case in ('nominal','half_step'):
                self.assertTrue(native(case)['clean_working_416'])
                self.assertGreater(native(case)['motion_min_loom_mm'],0.)
            for case in ('held_open','unpowered','release','near_zero'):
                self.assertFalse(native(case)['sim_retained'])
            self.assertLess(native('release')['end_normal_N'],.02)
            limp=native('unpowered')
            self.assertEqual(limp['motion_min_loom_part'],'tap_index_dip')
            self.assertEqual(limp['motion_min_loom_mm'],gap)
            self.assertEqual(limp['approach_min_loom_mm'],gap)
            self.assertGreater(limp['max_actual_thumb_cmc_deg'],60.)
            self.assertEqual(limp['peak_torque_Nm'],0.)
            self.assertGreater(limp['forb_peak_N'],0.)

    @unittest.skipUnless(PROD,'production export pending')
    def test_native_wraps(self):
        for case,parts,gap in [('32_nominal',3,1.173),('32_half_step',3,1.164),('40_nominal',4,.952)]:
            raw=read(OUT/'full'/('fit_strip_'+case+'.json'))
            m=raw['result']
            self.assertTrue(m['power_wrap_safe_retained'])
            self.assertFalse(m['pad_only_clean'] or m['safety_contact_failure'])
            self.assertEqual(m['unacceptable_contact_count'],0)
            self.assertEqual(m['structural_wrap_contact_count'],parts)
            self.assertLess(m['pad_load_share'],.60)
            self.assertTrue(m['within_60deg_cmc'] and m['curl_rule_2_2mm_ok'])
            self.assertFalse(m['torque_saturated'])
            self.assertEqual(m['motion_min_loom_part'],'tap_little_pip')
            self.assertEqual(m['motion_min_loom_mm'],gap)
            self.assertGreater(m['wire_table_min_mm'],0.)
            self.assertEqual(len(raw['references_built']),55)
            if 'reference_requests_cumulative' in raw:
                self.assertEqual(set(raw['reference_requests_cumulative']),set(raw['references_built']))

    @unittest.skipUnless(PROD,'production export pending')
    def test_native_wrap_controls(self):
        verdict=read(OUT/'controls/fit_strip_32.json')
        self.assertEqual(verdict['manifest_sha256'],read(OUT/'model.json')['manifest_sha256'])
        self.assertEqual(verdict['wire_stamp'],BANK)
        self.assertTrue(verdict['nominal_hold_ok'])
        self.assertTrue(verdict['pickup_controls_ok'])
        self.assertTrue(all(verdict['native_controls'].values()))
        self.assertTrue(all(verdict['extra_checks'].values()))
        cases=['held_open','unpowered','release','slick','half_step']
        results={}
        for name in cases:
            raw=read(OUT/'full'/f'fit_strip_32_{name}.json')
            self.assertEqual(raw['mode'],name)
            self.assertEqual(raw['name'],'fit_strip')
            self.assertEqual(raw['mass_g'],32)
            result=results[name]=raw['result']
            self.assertEqual(result['sim_retained'],name=='half_step')
            self.assertEqual(result['power_wrap_safe_retained'],name=='half_step')
            self.assertGreater(result['motion_min_loom_mm'],0.)
            self.assertGreater(result['wire_table_min_mm'],0.)
            self.assertFalse(result['safety_contact_failure'])
            self.assertFalse(result['torque_saturated'])
            self.assertFalse(result['fixture_hits'] or result['self_hits'])
        self.assertEqual(verdict['native_cases'],[results[n]['case'] for n in cases])
        for name in ('held_open','unpowered'):
            self.assertLess(abs(results[name]['end_lift_mm']),.1)
            self.assertEqual(results[name]['end_normal_N'],0.)
        self.assertEqual(results['unpowered']['peak_torque_Nm'],0.)
        self.assertIn('limits',results['unpowered']['failed'].split())
        self.assertLess(results['release']['end_lift_mm'],-50.)
        self.assertLess(results['release']['end_normal_N'],.02)
        self.assertGreater(results['slick']['max_slip_mm'],60.)
        self.assertGreater(results['slick']['end_normal_N'],2.)
        self.assertEqual(read(OUT/'full/fit_strip_32_slick.json')['settings'],{'mu':.08})
        self.assertAlmostEqual(read(OUT/'screen/fit_strip_32_unpowered.json')['score']['excess_deg'],.42214)
        self.assertLess(results['half_step']['max_slip_mm'],5.)

    @unittest.skipUnless(PROD,'production export pending')
    def test_placement(self):
        for name,g in [('fit_stop',95),('fit_stop',105),('fit_strip',32),('fit_strip',40)]:
            for k,m in [('place','nominal'),('drop','release')]:
                key=f'{name}_{g}_{m}.json'
                native=read(OUT/'screen'/key)
                p=read(OUT/k/key)
                self.assertEqual(native['controls_sha256'],p['metrics']['prefix_sha256'])
                self.assertEqual(native['score'],p['result']['score'])
                self.assertTrue(p['metrics']['matched_reference'])
                self.assertEqual(p['metrics']['geoms'],read(OUT/'model.json')['slabs'])
                if k=='place':
                    self.assertTrue(p['metrics']['supported_before_open'])
                    self.assertAlmostEqual(p['metrics']['open_s'],5.55)
                    self.assertAlmostEqual(p['metrics']['retreat_end_s'],6.55)
                else:
                    self.assertAlmostEqual(p['metrics']['open_s'],3.30)
                    self.assertIsNone(p['metrics']['retreat_end_s'])
                self.assertTrue(p['metrics']['clean_end_release'])
                self.assertLess(p['metrics']['end_hand_normal_N'],.02)
                self.assertLess(p['metrics']['peak_hand_normal_after_open_N'],.02)
                self.assertTrue(p['metrics']['end_supported'])
                self.assertGreater(p['metrics']['final_mj_gap_mm'],0.)
                self.assertEqual(p['metrics']['profile_excess_deg'],0.)
                self.assertFalse(p['result']['fixture_contacts'] or p['result']['self_contacts'])
                if k=='place':
                    self.assertTrue(p['metrics']['upright_within_5deg'])
                    self.assertEqual(p['metrics']['settled_within_1mm'],name=='fit_stop')
                    self.assertAlmostEqual(p['metrics']['stage_retraction_mm'],45.,delta=.02)
                    self.assertLess(p['metrics']['first_support_s'],p['metrics']['open_s'])

    @unittest.skipUnless(PROD,'production export pending')
    def test_continuation(self):
        a=read(OUT/'identity.json')
        self.assertEqual(a['manifest_sha256'],read(OUT/'model.json')['manifest_sha256'])
        self.assertEqual(a['wire_stamp'],BANK)
        self.assertEqual(len(a['identical_prefixes']),4)
        self.assertEqual(len(a['sha256']),16)
        for key,h in a['sha256'].items():
            self.assertEqual(digest(OUT/key),h)
        for key,entry in a['identical_prefixes'].items():
            self.assertEqual(entry['held_prefix_steps'],4550)
            self.assertEqual(entry['shared_drop_steps'],3301)
            self.assertAlmostEqual(entry['first_changed_drop_command_s'],3.301)
            self.assertTrue(entry['joint_state_at_lower_start_unchanged'])
            if key.startswith('fit_strip'):
                self.assertEqual(entry['passive_observation_shared_steps'],7050)
        self.assertEqual(a['passive_observation_shared_half_steps'],14100)

    @unittest.skipUnless(PROD,'production export pending')
    def test_release_clearance(self):
        for key in ('fit_stop_95','fit_stop_105','fit_strip_32','fit_strip_40'):
            for phase,mode,end in [('place','nominal',7.05),('drop','release',4.55)]:
                name=key+'_'+mode
                d=read(OUT/'clearance'/phase/(name+'.json'))
                self.assertEqual(d['trace_sha256'],digest(OUT/'paths_data'/(name+'.npz')))
                self.assertEqual(d['manifest_sha256'],read(OUT/'model.json')['manifest_sha256'])
                self.assertEqual(d['wire_stamp'],BANK)
                self.assertEqual(d['case'],name)
                self.assertEqual(d['phase'],phase)
                self.assertEqual(d['counts'],{'solid':361,'reference':55})
                self.assertEqual(d['time_s'][0],0.)
                self.assertAlmostEqual(d['time_s'][-1],end)
                self.assertLess(max(t2-t1 for t1,t2 in zip(d['time_s'],d['time_s'][1:])),.025001)
                self.assertTrue(d['all_positive'])
                self.assertEqual(set(d['minima']),{'reference_object','reference_table',
                      'final_reference_object','final_solid_object','final_solid_table'})
                self.assertTrue(all(v['gap_mm']>0. for v in d['minima'].values()))
                m=read(OUT/phase/(name+'.json'))['metrics']
                self.assertAlmostEqual(d['minima']['final_solid_object']['gap_mm'],m['final_mj_gap_mm'],delta=.0001)

    @unittest.skipUnless(PROD,'production export pending')
    def test_current_controls(self):
        for name,grams,mode in [('fit_stop',95,'near_zero'),('fit_stop',105,'near_zero'),
                                 ('fit_strip',32,'slick'),('fit_strip',40,'slick')]:
            def case(suffix):
                return read(OUT/'screen'/f'{name}_{grams}_{suffix}.json')
            nominal=case('nominal')
            for label in ('held_open','unpowered',mode,'release'):
                negative=case(label)
                self.assertFalse(negative['score']['retained'])
                self.assertLess(negative['score']['end_lift_mm'],15.)
                if label!='held_open':
                    self.assertEqual(nominal['spec'],negative['spec'])
            self.assertEqual(case('unpowered')['score']['peak_torque_Nm'],0.)
            self.assertLess(case('release')['score']['end_normal_N'],.02)
            self.assertGreater(case('release')['end_clearance']['final_mj_gap_mm'],0.)
            self.assertEqual(case('half_step')['dt_s'],.0005)
            self.assertEqual(case('half_step')['spec'],nominal['spec'])
            self.assertTrue(case('half_step')['dynamics_candidate'])
            for label in (mode,'unpowered'):
                self.assertEqual(case(label)['controls_sha256'],nominal['controls_sha256'])
        for name,grams,expected in [('fit_stop',75,True),('fit_stop',95,False),
                                   ('fit_strip',32,True),('fit_strip',40,False)]:
            n=read(OUT/'screen'/f'{name}_{grams}_nominal.json')
            u=read(OUT/'screen'/f'{name}_{grams}_mu20.json')
            self.assertEqual(u['controls_sha256'],n['controls_sha256'])
            self.assertEqual(u['actual_contact_mu'],[.20])
            self.assertEqual(u['dynamics_candidate'],expected)
            for label in ('left','right'):
                file=OUT/'screen'/f'{name}_{grams}_{label}.json'
                if file.exists():
                    perturbed=read(file)
                    self.assertEqual(perturbed['controls_sha256'],n['controls_sha256'])
                    self.assertEqual(perturbed['spec'],n['spec'])
                    self.assertEqual(perturbed['actual_contact_mu'],[.25])

    @unittest.skipUnless(PROD,'production export pending')
    def test_final_wire_scan(self):
        model=read(OUT/'model.json')
        refs=read(OUT/'moving/reference_bounds.json')
        self.assertFalse(refs['prior_motion'])
        self.assertEqual(refs['working_sha256'],model['manifest_sha256'])
        self.assertEqual(refs['targets'],read(OUT/'terminals.json')['targets'])
        self.assertEqual(refs['wire_stamp'],model['wire_stamp'])
        self.assertEqual(set(refs['results']),{'fit_stop_95_nominal','fit_stop_105_nominal',
          'fit_strip_32_nominal','fit_strip_40_nominal'})
        for k,r in refs['results'].items():
            self.assertEqual(r['trace_sha256'],digest(OUT/'traces'/(k+'.npz')))
            self.assertEqual(len(r['parts']),55)
            self.assertEqual(r['sample_count'],183)
            self.assertTrue(all(m[0]>0. for m in r['minimum'].values()))
            self.assertEqual(r['parts']['loom_thumb_mcp']['triangles'],998274)
            for phase,suffix,folder in [('screen','nominal','traces'),('place','nominal','paths_data'),
                                        ('drop','release','paths_data')]:
                key=k.removesuffix('nominal')+suffix
                w=read(OUT/'moving'/phase/(key+'.json'))
                self.assertEqual(w['bank'],BANK)
                self.assertFalse(w['prior_motion'])
                self.assertEqual(w['wires'],100)
                self.assertFalse(w['warnings'])
                self.assertTrue(w['meets_loom_margin_at_samples'])
                self.assertTrue(all(e['mm']>=.50 for e in w['strip'].values()))
                self.assertEqual(w['trace_sha256'],digest(OUT/folder/(key+'.npz')))
                self.assertEqual(w['motion_input_sha256'],digest(OUT/phase/(key+'.json')))
                self.assertEqual(w['guard_sha256'],model['source_sha256']['slim/architecture/motion_guard.py'])

    @unittest.skipUnless(PROD,'production export pending')
    def test_full_rate_profile(self):
        counts={'screen':(7,4551),'drop':(4,1251),'place':(4,2501)}
        for phase,(n,states) in counts.items():
            cases=list((OUT/'profile_trace'/phase).glob('*.json'))
            self.assertEqual(len(cases),n)
            for f in cases:
                a=read(f)
                self.assertEqual(a['wire_stamp'],BANK)
                self.assertEqual(a['manifest_sha256'],read(OUT/'model.json')['manifest_sha256'])
                self.assertEqual(a['states'],states)
                self.assertEqual(a['dt_s'],.001)
                self.assertEqual(a['input_sha256'],digest(OUT/phase/f.name))
                folder='traces' if phase=='screen' else 'paths_data'
                self.assertEqual(a['trace_sha256'],digest(OUT/folder/(f.stem+'.npz')))
                self.assertLess(a['command_residual_deg'],1e-9)
                self.assertEqual(a['warning_states'],0)
                self.assertGreaterEqual(a['minimum_limit_reserve_deg'],-1e-9)
                self.assertLessEqual(a['max_cmc_deg'],60.)
                self.assertEqual(len(a['strip']),3)
                self.assertTrue(all(r['mm']>=.5 for r in a['strip'].values()))

    @unittest.skipUnless((OUT/'paths/method.json').is_file(),'production motion replay unavailable')
    def test_motion_identity(self):
        m=read(OUT/'paths/method.json')
        self.assertEqual(m['method'],'166c4117d7058d1bfa3507548890986188dce09f4821f2969efbd5b555b07a59')
        self.assertEqual(m['scene'],'5b63a88b6dd3c76dfe92732b7817c44fc3d0c0e4086afbb5ee78637da8bf73c1')
        self.assertEqual(m['inventory'],'71d07a1f01666f4a07bf4c2ec65be07531f3fcea36b0f6877e2bbfc4969b4d00')
        self.assertEqual(m['allowlist'],'51c9f62bbb9c1e419bc4cd48a70728741cf1418ca8ad4c6d9f268b279426f099')
        self.assertEqual(m['wire_stamp'],BANK)
        self.assertEqual(m['parts'],416)
        self.assertEqual(m['hinges'],20)
        with (OUT/'motion.csv').open() as handle:
            rows=list(csv.DictReader(handle))
        self.assertEqual(len(rows),12)
        self.assertEqual(sum(int(r['achieved_legs']) for r in rows),300)
        self.assertTrue(all(r['achieved']=='clear' and r['command']=='clear' and
               int(r['legs_with_deficits'])==0 and float(r['max_sample_error_deg'])<=.075 for r in rows))
        for phase,n in (('screen',109),('place',105),('drop',86)):
            result=read(OUT/'summary.json')['motion_guard'][phase]
            self.assertEqual(result,dict(cases=4,achieved_legs=n,clear_cases=4))
        self.assertEqual(m['manifest_sha256'],read(OUT/'model.json')['manifest_sha256'])
        t=read(OUT/'terminals.json')
        self.assertEqual(set(m['terminal_pairs']),set(t['targets']))
        for name,x in m['terminal_pairs'].items():
            self.assertEqual(x['sha256'],t['targets'][name])
            self.assertEqual({n for a in x['exempt'] for n in a['parts']},
                             set(t['accounting'][name]['exempt']))
        for base in ('fit_stop_95','fit_stop_105','fit_strip_32','fit_strip_40'):
            for phase,mode in (('screen','nominal'),('place','nominal'),('drop','release')):
                key=base+'_'+mode
                f=OUT/'paths'
                if phase!='screen':
                    f=f/phase
                entry=read(f/(key+'.json'))
                self.assertEqual(entry['method'],m['method'])
                self.assertEqual(entry['manifest_sha256'],m['manifest_sha256'])
                folder='traces' if phase=='screen' else 'paths_data'
                self.assertEqual(entry['trace_sha256'],digest(OUT/folder/(key+'.npz')))
                if phase=='screen':
                    self.assertIn('open_to_pre',entry['checks'])
                    self.assertIn('command',entry['checks'])
                    self.assertIn('achieved',entry['checks'])
                    self.assertLessEqual(entry['checks']['achieved']['max_sample_error_deg'],.075)
                    reports=[r['report'] for r in entry['checks'].values()]
                else:
                    self.assertLessEqual(entry['max_sample_error_deg'],.075)
                    reports=[entry['command'],entry['achieved']]
                for r in reports:
                    self.assertFalse(r['motor_approval'])
                    self.assertEqual(r['accepted'],r['verdict']=='clear' and bool(r['legs']) and not r['reasons'])
                    if r['accepted']:
                        self.assertEqual(r['parts_checked'],416)
                        self.assertEqual(r['scene_sha256'],m['scene'])
                        self.assertEqual(r['required_gap_mm'],{'rigid':.4,'hinge':.2,'loom':.1,'loom_hinge':.02,'pads':0.})

    def test_no_promotions(self):
        if not (OUT/'summary.json').is_file():
            self.skipTest('summary not generated')
        s=read(OUT/'summary.json')
        self.assertFalse(s['external_load_rating'] or s['physical_clearance_or_motor_approval'])
        for r in s['archived_study_ladders'].values():
            self.assertFalse(r['checked_pickup_g'])
        if not PROD:
            self.assertFalse(s['working_manifest_sha256'] or s['frozen_ladders'])
            return
        for name,masses,holds in [('fit_stop',[95,105],[95,105]),('fit_strip',[32],[32,40])]:
            ladder=s['frozen_ladders'][name]
            self.assertEqual(ladder['untested_g'],[])
            self.assertEqual(ladder['checked_pickup_g'],masses)
            self.assertEqual(ladder['native_controls_g'],masses)
            self.assertEqual(ladder['full_native_hold_g'],holds)
            self.assertEqual(ladder['recorded_motion_guard_g'],holds)
        self.assertEqual({r['case']:(r['part'],r['gap_mm']) for r in s['unpowered_reference_intersections']},
            {'fit_stop_95_unpowered':('tap_index_dip',-.485),
             'fit_stop_105_unpowered':('tap_index_dip',-.501)})
        with (OUT/'trials.csv').open() as f:
            for row in csv.DictReader(f):
                if row['verdict']=='checked_pickup':
                    for key in ('dynamic_candidate','native_416_hold','negative_controls_and_half_step','guard','wire_samples','profile_samples'):
                        self.assertEqual(row[key],'True')
                self.assertTrue((OUT/row['evidence']).is_file())


if __name__=='__main__':
    unittest.main()
