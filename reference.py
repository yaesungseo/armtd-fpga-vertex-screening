"""Exact integer oracle for the +/-1 vertex kernel; Python standard library only."""
from pathlib import Path
from fractions import Fraction
import json
import math
import random

ROOT=Path(__file__).resolve().parent
S=1<<24


def quantize(x):
    if not math.isfinite(x):
        raise ValueError('non-finite value')
    f=Fraction.from_float(float(x))*S
    q=(abs(f.numerator)*2+f.denominator)//(2*f.denominator)
    if f<0: q=-q
    if not -(1<<31)<=q<(1<<31):
        raise ValueError('signed 32-bit overflow; no clipping permitted')
    return q


def signs(n,masks):
    if not 0<=n<=6 or any(type(m) is not int or not 0<=m<(1<<n) for m in masks):
        raise ValueError('invalid joint count or dependency mask')
    return [[-1 if (v&m).bit_count()%2 else 1 for m in masks] for v in range(1<<n)]


def oracle(n,A,b,masks):
    if not 1<=len(A)<=65535 or len(b)!=len(A) or len(masks)>511:
        raise ValueError('unsupported shape')
    if any(len(row)!=len(masks) for row in A):
        raise ValueError('ragged matrix')
    if any(type(x) is not int or not -(1<<31)<=x<(1<<31) for x in [*b,*[x for row in A for x in row]]):
        raise ValueError('invalid integer coefficient')
    ss=signs(n,masks)
    margins=[max(sum(a*s for a,s in zip(row,sv))-bi for row,bi in zip(A,b)) for sv in ss]
    guard=(len(masks)+2)//2
    raw=sum(1<<v for v,m in enumerate(margins) if m<=0)
    conservative=sum(1<<v for v,m in enumerate(margins) if m<=guard)
    assert all(-(1<<47)<=m<(1<<47) for m in margins)
    return margins,raw,conservative


def checks():
    assert oracle(1,[[S]],[0],[1])[0]==[S,-S]
    assert oracle(2,[[S]],[0],[3])[0]==[S,-S,-S,S]
    assert oracle(0,[[]],[1],[])[1]==1
    assert oracle(0,[[]],[-1],[])[1]==0
    assert quantize(0.5/S)==1 and quantize(-0.5/S)==-1
    for x in [128,-128-1/S,float('nan'),float('inf')]:
        try: quantize(x)
        except ValueError: continue
        raise AssertionError('accepted invalid float')
    for args in [(7,[[1]],[1],[0]),(1,[[1]],[1],[2]),(1,[],[],[])]:
        try: oracle(*args)
        except ValueError: continue
        raise AssertionError('accepted invalid contract')


def main():
    checks(); rng=random.Random(20261104)
    cases=[]
    def add(label,n,A,b,masks): cases.append(dict(label=label,n=n,A=A,b=b,masks=masks))
    add('empty_terms',0,[[]],[0],[])
    add('constant_reject',6,[[],[]],[0,-7],[])
    add('constant_keep',6,[[]],[7],[])
    add('one_joint',1,[[S]],[0],[1])
    add('two_joint_parity',2,[[S]],[0],[3])
    add('all_masks',6,[[i-32 for i in range(64)]],[0],list(range(64)))
    add('no_vertex_inside',1,[[S],[-S]],[-1,-1],[1])
    add('all_vertices_inside',6,[[1]], [2],[63])
    add('widen_before_negate',6,[[-(1<<31)]],[-(1<<31)],[63])
    add('max_terms',6,[[-(1<<31)]*511],[(1<<31)-1],[63]*511)
    add('positive_overflow_guard',6,[[(1<<31)-1]*511],[-(1<<31)],[0]*511)
    add('more_than_255_rows',2,[[1]]*257,[-i for i in range(257)],[3])
    for i in range(80):
        n=rng.randrange(7); r=rng.randrange(1,10); d=rng.randrange(0,32)
        masks=[rng.randrange(1<<n) for _ in range(d)]
        A=[[rng.randint(-(1<<31),(1<<31)-1) for _ in range(d)] for _ in range(r)]
        b=[rng.randint(-(1<<31),(1<<31)-1) for _ in range(r)]
        add(f'random_{i}',n,A,b,masks)
    # False discard for UNGUARDED rounding: two terms .51+.51 and b=1.03
    # (all in LSB units) => true margin=-.01, rounded margin=+1.
    near=dict(label='near_boundary_false_discard',joints=0,
              A=[[0.51/S,0.51/S]],b=[1.03/S],masks=[0,0],margins=[-0.01/S],keep=True)
    # opposite direction: true positive, rounded zero (extra keep)
    near2=dict(label='near_boundary_extra_keep',joints=0,
               A=[[0.49/S]],b=[0.48/S],masks=[0],margins=[0.01/S],keep=False)
    path=ROOT/'results'/'fixtures.json'
    real=json.loads(path.read_text()) if path.exists() else []
    results=[]
    for f in [near,near2,*real]:
        n=f['joints']; masks=[int(x) for x in f['masks']]
        A=[[quantize(x) for x in row] for row in f['A']]; b=[quantize(x) for x in f['b']]
        margins,raw,guarded=oracle(n,A,b,masks)
        tolerance=(len(masks)+1)/(2*S)
        maxerr=max(abs(m/S-orig) for m,orig in zip(margins,f['margins']))
        assert maxerr<=tolerance+1e-12
        # Exact per-row input quantization bound, using binary rational inputs.
        for qr,row,qb,bi in zip(A,f['A'],b,f['b']):
            err=sum(abs(Fraction(q,S)-Fraction.from_float(float(a))) for q,a in zip(qr,row))
            err+=abs(Fraction(qb,S)-Fraction.from_float(float(bi)))
            assert err<=Fraction(len(masks)+1,2*S)
        original_bits=sum(1<<v for v,m in enumerate(f['margins']) if m<=0)
        assert original_bits & ~guarded == 0, 'guard discarded an original retained vertex'
        record=dict(label=f['label'],rows=len(A),terms=len(masks),joints=n,
            raw_vertex_mismatches=(original_bits^raw).bit_count(),
            guarded_extra_vertices=(guarded & ~original_bits).bit_count(),
            original_keep=bool(original_bits),raw_keep=bool(raw),guarded_keep=bool(guarded),
            max_margin_abs_error=maxerr,margin_error_bound=tolerance,
            cycles_no_stalls=len(A)*(len(masks)+1)+1,
            minimum_input_bytes=4+len(A)*(4+5*len(masks)))
        results.append(record)
        add(f['label'],n,A,b,masks)
    assert results[0]['original_keep'] and not results[0]['raw_keep'] and results[0]['guarded_keep']
    lines=[str(len(cases))]
    for f in cases:
        n,A,b,masks=(f[k] for k in ('n','A','b','masks'))
        margins,raw,guarded=oracle(n,A,b,masks)
        lines.append(f'{n} {len(A)} {len(masks)} {raw:016X} {guarded:016X}')
        for ri,(row,bi) in enumerate(zip(A,b)):
            lines.append(f'{bi & 0xffffffff:08X} {1 if ri%11==3 else 0}')
            for j,(a,m) in enumerate(zip(row,masks)):
                lines.append(f'{a & 0xffffffff:08X} {m:02X} {1 if (j+ri)%13==4 else 0}')
        lines.extend(f'{m & ((1<<48)-1):012X}' for m in margins)
    (ROOT/'vectors.txt').write_text('\n'.join(lines)+'\n')
    real_results=results[2:]
    summary=dict(total_cases=len(cases),synthetic_cases=len(cases)-len(real),real_cases=len(real),
        raw_real_vertex_mismatches=sum(r['raw_vertex_mismatches'] for r in real_results),
        raw_real_keep_changes=sum(r['original_keep']!=r['raw_keep'] for r in real_results),
        guarded_real_extra_vertices=sum(r['guarded_extra_vertices'] for r in real_results),
        max_real_margin_error=max((r['max_margin_abs_error'] for r in real_results),default=None),
        fixture_results=results)
    (ROOT/'results').mkdir(exist_ok=True)
    (ROOT/'results'/'reference_results.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(f'REFERENCE PASS: {len(cases)} cases, {len(real)} real; raw real vertex mismatches: {summary["raw_real_vertex_mismatches"]}')
    print('Synthetic boundary case: raw falsely discards; guarded retains as intended.')


if __name__=='__main__': main()
