"""Node C 운전 및 분석 | run_node_c.sh가 있는 폴더에서 실행
  ./run_node_c.sh --run     10분 이상 운전하고 자동 분석
  ./run_node_c.sh --report           최근 실운전 형식의 CSV 재분석 (장치 사용 없음)
  ./run_node_c.sh --report --label   실제 정답을 EVENT 순으로 일괄 입력 후 분석
  ./run_node_c.sh --report --session 20261211_153000_123456
  ./run_node_c.sh --report --csv logs/classifications_....csv
  ./run_node_c.sh --report --false-triggers 1 --extension-errors 0

30_node_c_uart.py, node_c_stats.py의 기존 CSV를 읽는 신규 분석 코드.
PBL SYS-4, AI-6 및 부록 C-1. 35번의 혼동행렬 방향(행=정답)을 따른다.
로그 원본은 그대로 둔다. truth.csv에서 actual_id, light_adc, note만 편집 가능.
0~253은 팀 클래스 ID, 254=EMPTY, 255=UNKNOWN. Tap은 정답으로 쓰지 않는다.
실측/모의 구분과 회차별 결과를 유지한다. 별도 설치 없이 표준 라이브러리만 사용.
"""
import argparse
import csv
import math
import os
import re
import signal
import statistics as st
import subprocess
import sys
import tempfile
import time
from collections import Counter
from datetime import datetime
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LOG = ROOT / 'logs'
NAMES = {254: 'EMPTY', 255: 'UNKNOWN'}
TRUTH = 'event_no ref_seq time_s predicted_id tap actual_id light_adc note'.split()


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def read(path, fields):
    with path.open(encoding='utf-8-sig', newline='') as f:
        data = csv.DictReader(f)
        require(set(fields).issubset(data.fieldnames or []), f'{path.name} 열 확인 필요 {fields}')
        for i, row in enumerate(data, 2):
            require(None not in row and all(v is not None for v in row.values()),
                    f'{path.name} {i}행이 불완전합니다.')
            yield {k: v.strip() for k, v in row.items()}


def save(path, rows):
    with tempfile.NamedTemporaryFile('w', encoding='utf-8-sig', newline='',
                                     dir=path.parent, delete=False) as f:
        csv.writer(f).writerows(rows)
    os.replace(f.name, path)


def integer(s, low=0, high=255):
    n = int(s)
    require(low <= n <= high, f'값 범위 오류 {s} ({low}~{high})')
    return n


def label(s):
    s = s.strip().upper()
    if s in ('', '-', '?'):
        return None
    if s in NAMES.values():
        return 254 if s == 'EMPTY' else 255
    return integer(int(s, 16) if s.startswith('0X') else s)


def name(n):
    return NAMES.get(n, str(n))


def num(s):
    x = float(s)
    require(math.isfinite(x) and x >= 0, f'시간값 오류 {s}')
    return x


def p95(values):
    ordered = sorted(values)
    i = (len(values)-1)*.95
    j = int(i)
    return ordered[j] + (ordered[math.ceil(i)] - ordered[j]) * (i-j)


def run_board(args):
    # 30번을 독립 프로세스로 실행한다. 시작 메시지가 나온 뒤에만 시계를 시작한다.
    LOG.mkdir(exist_ok=True)
    before = set(LOG.glob('classifications_*.csv'))
    console = LOG / ('console_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f') + '.txt')
    cmd = [sys.executable, '-u', str(ROOT/'src'/'30_node_c_uart.py'), '--th', '0.75',
           '--cooldown', '0.8', '--port', args.port, '--model', str(args.model.resolve())]
    print('실제 IMU·UART 운전 시작. 602초 뒤 자동 종료합니다. 조기 종료는 Ctrl+C입니다.')
    with console.open('x', encoding='utf-8') as out:
        child = subprocess.Popen(cmd, cwd=ROOT, stdout=out, stderr=subprocess.STDOUT,
                                 start_new_session=True)
        def stop():
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
        start = None
        launched = time.monotonic()
        minute = 1
        def display(stream):
            nonlocal start, minute
            for line in stream:
                if start is None and 'Node C 시작' in line:
                    start = time.monotonic()
                if 'confidence=' not in line:
                    print(line, end='', flush=True)
            if start is not None and time.monotonic()-start >= minute*60:
                print(f'{minute}분 경과', flush=True)
                minute += 1
        try:
            with console.open(encoding='utf-8', errors='replace') as stream:
                while child.poll() is None:
                    display(stream)
                    if start is None and time.monotonic()-launched > 60:
                        stop()
                        raise ValueError(f'30번 시작 메시지를 확인할 수 없습니다. {console}')
                    if start is not None and time.monotonic()-start >= 602:
                        stop()
                        break
                    time.sleep(.2)
        except KeyboardInterrupt:
            stop()
        finally:
            if child.poll() is None:
                try:
                    child.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    child.terminate()
                    child.wait(timeout=5)
    require(child.returncode == 0, '30번 실행 오류. 원본 로그를 보존했습니다.\n' +
            console.read_text(encoding='utf-8', errors='replace')[-900:])
    new = set(LOG.glob('classifications_*.csv')) - before
    require(len(new) == 1, '새 로그가 하나로 확인되지 않습니다. --csv로 직접 선택하세요.')
    path = new.pop()
    stamp = path.stem[len('classifications_'):]
    dest = LOG / ('console_' + stamp + '_run.txt')
    if not dest.exists():
        console.rename(dest)
    return path


def select(args):
    if args.run:
        return run_board(args)
    if args.csv:
        return args.csv.resolve()
    if args.session:
        require(re.fullmatch(r'\d{8}_\d{6}(_\d+)?', args.session), '시험 일시 형식 오류')
        return LOG/f'classifications_{args.session}.csv'
    pattern = 'classifications_*.csv'
    matches = sorted(LOG.glob(pattern))
    require(matches, '해당 분류 CSV가 없습니다. UART 운전으로 먼저 기록하거나 --csv로 분류 로그를 지정하세요.')
    return matches[-1]


def parse_events(path):
    fields = 'time_s kind event_no ref_seq class_id confidence_pct latency_ms'.split()
    events, marks = {}, set()
    prev = 0
    for r in read(path, fields):
        t = num(r['time_s'])
        require(t >= prev, '분류 로그 시간 역전')
        prev = t
        n = integer(r['event_no'], 1, 10**9)
        key = (integer(r['ref_seq']), integer(r['class_id']),
               integer(r['confidence_pct'], 0, 100), integer(r['latency_ms'], 0, 65535))
        if r['kind'] == 'EVENT':
            require(n == len(events)+1, f'EVENT 번호 중복 또는 누락 {n}')
            events[n] = (t, *key)
        else:
            require(r['kind'] == 'MARK_ERROR' and n in events and events[n][1:] == key,
                    f'Tap과 원래 EVENT가 일치하지 않습니다. {n}')
            marks.add(n)
    return events, marks


def get_truth(path, events, marks, interactive):
    rows = [[str(n), str(e[1]), f'{e[0]:.6f}', str(e[2]), str(int(n in marks)), '', '', '']
            for n,e in events.items()]
    old = list(read(path, TRUTH)) if path.exists() else []
    require(len(old) <= len(rows), '정답표가 원본보다 깁니다. 시험 일시를 확인하세요.')
    seen = set()
    for r in old:
        n = int(r['event_no'])
        require(n in events and n not in seen, f'정답표 번호 오류 {n}')
        seen.add(n)
        row = rows[n-1]
        require(int(r['ref_seq']) == int(row[1]) and int(r['predicted_id']) == int(row[3])
                and abs(num(r['time_s'])-float(row[2])) < .00001, f'{n}번 정답표 연결 오류')
        row[5:] = [r[k] for k in TRUTH[5:]]
        label(row[5])
        if row[6]:
            integer(row[6], 0, 4095)
    if not path.exists() and not rows:
        save(path, [TRUTH])
    if interactive and rows:
        print('시험', path.parent.name, '| 순번, 시간(s), 예측값, Tap, 기존 정답')
        for row in rows:
            print(f'{row[0]:>4}  {row[2]:>12}  {row[3]:>4}  {row[4]}  {row[5] or "-"}')
        print(f'실제 정답 {len(rows)}개를 순서대로 공백 또는 쉼표로 구분해 입력하세요.')
        s = input('미확인·시험 제외는 - , Enter는 기존 값 유지 > ').strip()
        if s:
            values = [label(v) for v in re.split(r'[,\s]+', s)]
            require(len(values) == len(rows), f'입력 {len(values)}개, 필요 {len(rows)}개. 기존 정답 유지.')
            for row, value in zip(rows, values):
                row[5] = '' if value is None else str(value)
    if len(rows) != len(old) or (interactive and rows):
        if old:
            (path.parent / ('truth_backup_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.csv')).write_bytes(path.read_bytes())
        save(path, [TRUTH, *rows])
    return {int(row[0]): (label(row[5]), row[6], row[7]) for row in rows}


def analyze(path, args):
    require(path.name.startswith('classifications_') and path.suffix == '.csv', 'classifications_*.csv를 지정하세요.')
    stamp = path.stem[len('classifications_'):]
    require(re.fullmatch(r'\d{8}_\d{6}(_\d+)?', stamp), '30번 CSV의 원래 일시가 필요합니다.')
    parent = path.parent
    mock = 'mock_b' in path.resolve().parts
    dest = parent/'reports'/stamp
    events, marks = parse_events(path)
    intervals, elapsed = [], 0.
    for row in read(parent/f'sampling_{stamp}.csv', ['time_s','dt_ms']):
        t = num(row['time_s'])
        require(t >= elapsed, '샘플 시간 역전')
        elapsed = t
        intervals.append(num(row['dt_ms']))
    require(intervals and elapsed > 0 and sum(intervals) > 0, '샘플링 데이터가 부족합니다.')
    gestures = Counter(r['gesture'] for r in read(parent/f'events_{stamp}.csv', ['time_s', 'gesture']))
    dest.mkdir(parents=True, exist_ok=True)
    truth = get_truth(dest/'truth.csv', events, marks, args.label)
    obs = dest/'observations.csv'
    counts = ['false_triggers','extension_errors']
    manual = dict.fromkeys(counts,'')
    if obs.exists():
        data = list(read(obs, counts))
        require(len(data) == 1, 'observations.csv는 한 행만 입력하세요.')
        manual = data[0]
    for k in counts:
        if getattr(args, k) is not None:
            manual[k] = str(getattr(args,k))
        if manual[k]:
            integer(manual[k], 0, 10**9)
    if not obs.exists() or any(getattr(args,k) is not None for k in counts):
        save(obs, [counts, [manual[k] for k in counts]])
    # 매번 새 결과 폴더에 보존한다. 정답표는 같은 회차에서만 재사용한다.
    out = dest/datetime.now().strftime('analysis_%Y%m%d_%H%M%S_%f')
    out.mkdir()
    lat = [e[4] for e in events.values()]
    pred = Counter(e[2] for e in events.values())
    total = len(events)
    labeled = [(r[0], events[n][2]) for n,r in truth.items() if r[0] is not None]
    normal = [(a,b) for a,b in labeled if a < 254]
    classes = Counter(a for a,b in normal)
    hits = sum(a==b for a,b in normal)
    matrix = Counter(labeled)
    header = 'event_no actual_id predicted_id confidence_pct light_adc latency_ms note ref_seq time_s tap correct'.split()
    detail = [header]
    for n,(t,seq,p,conf,ms) in events.items():
        a,light,note = truth[n]
        detail.append([n, a if a is not None else '', p, conf, light, ms, note, seq,
                       f'{t:.6f}', int(n in marks), '' if a is None else int(a==p)])
    save(out/'trials.csv', detail)
    save(out/'classes.csv', [['class_id','class','count','percent']] +
         [[k,name(k),v,round(100*v/total,3)] for k,v in sorted(pred.items())])
    grid = []
    if labeled:
        ids = sorted({a for a,b in labeled} | {b for a,b in labeled if b < 254})
        cols = sorted(set(ids) | {b for a,b in labeled} | {255})
        grid = [['actual/predicted', *map(name,cols), 'total']]
        for a in ids:
            line = [matrix[a,b] for b in cols]
            grid.append([name(a), *line, sum(line)])
        save(out/'confusion_matrix.csv', grid)
    mode = '모의시험 · 실측 제외' if mock else 'Node C 운전 로그'
    info = [
        ('시험', stamp), ('구분', mode), ('C 기록 시간(s)', f'{elapsed:.3f}'),
        ('C 기록 600초 이상', '예' if elapsed >= 600 else '아니요'),
        ('샘플 간격 수', len(intervals)), ('샘플링(Hz)', f'{1000/st.mean(intervals):.3f}'),
        ('간격 평균(ms)', f'{st.mean(intervals):.3f}'), ('간격 표준편차(ms)', f'{st.pstdev(intervals):.3f}'),
        ('간격 p95(ms)', f'{p95(intervals):.3f}'), ('최대 간격(ms)', f'{max(intervals):.3f}'),
        ('수신 EVENT 수', total), ('분당 EVENT 수', f'{60*total/elapsed:.2f}'),
        ('정상 ID 예측 수(EMPTY·UNKNOWN 제외)', sum(v for k,v in pred.items() if k<254)),
        ('예측 분포', ', '.join(f'{name(k)} {v}건' for k,v in sorted(pred.items())) or '수신 없음'),
        ('Tap 표시 수', len(marks)), ('제스처 명령', ', '.join(f'{k} {v}회' for k,v in sorted(gestures.items())) or '0회'),
        ('오트리거 수(관찰)', manual['false_triggers'] or '미입력'),
        ('확장 오류 수(관찰)', manual['extension_errors'] or '미입력'),
        ('정답 입력 수', f'{len(labeled)}/{total}'), ('일반 물체 정답별 횟수', str(dict(sorted(classes.items()))) if classes else '없음'),
        ('일반 물체 정확도', f'{hits}/{len(normal)} ({100*hits/len(normal):.2f}%)' if normal else '산출 불가'),
        ('3종 각 10회 정답 입력분 기준', ('80% 이상' if hits >= 24 else '80% 미만')
         if len(classes)==3 and set(classes.values())=={10} else '구성 미충족')]
    if lat:
        med, p = st.median(lat), p95(lat)
        info += [('EVENT 지연 중앙값(ms)', f'{med:.2f}'), ('EVENT 지연 p95(ms)', f'{p:.2f}'),
                 ('중앙값 ≤800, p95 ≤1500 (수신값 기준)', '범위 내' if med<=800 and p<=1500 else '범위 초과')]
    else:
        info.append(('EVENT 지연', '수신 없음 · 산출 불가'))
    console = parent/f'console_{stamp}_run.txt'
    if console.exists():
        s = console.read_text(encoding='utf-8', errors='replace')
        info += [('HEARTBEAT LOST 출력 수', s.count('HEARTBEAT LOST')),
                 ('ACK TIMEOUT 출력 수', s.count('ACK TIMEOUT'))]
    save(out/'summary.csv', [['항목','결과'], *info])
    text = '\n'.join(f'{k}  {v}' for k,v in info)
    if grid:
        text += '\n\n혼동행렬 (행은 실제, 열은 예측)\n' + '\n'.join('\t'.join(map(str,r)) for r in grid)
    else:
        text += '\n혼동행렬은 실제 정답 입력 후 생성됩니다.'
    text += ('\n\nTap은 오류 표시입니다. 정확도는 정답을 입력한 일반 물체만 대상으로 하며 UNKNOWN·EMPTY 예측도 오답에 포함합니다.'
             '\n처리량은 C가 수신한 EVENT 기준입니다. 누락된 시도는 A·B 로그와 대조하세요.'
             '\n지연은 B의 latency_ms 전체를 사용합니다. 3노드 무중단 여부와 측정 구간은 각 노드 로그로 확인하세요.')
    if mock:
        text += '\n모의 입력과 가상 시각을 사용한 결과는 실측 성적에서 제외하세요.'
    (out/'report.txt').write_text(text+'\n', encoding='utf-8-sig')
    print(text)
    print('\n결과 폴더', out)
    print('정답표', dest/'truth.csv')
    print('오트리거·확장 오류 관찰표', obs)
    if total and len(labeled) < total:
        print('정답 입력·재분석 명령', './run_node_c.sh --report --csv', path, '--label')
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = p.add_mutually_exclusive_group()
    g.add_argument('--run', action='store_true', help='실제 30번을 실행합니다.')
    g.add_argument('--csv', type=Path)
    g.add_argument('--session')
    p.add_argument('--label', action='store_true')
    p.add_argument('--false-triggers', type=int)
    p.add_argument('--extension-errors', type=int)
    p.add_argument('--port', default='/dev/ttyAMA0')
    p.add_argument('--model', type=Path, default=ROOT/'models/gesture_mlp.npz')
    args = p.parse_args()
    try:
        path = select(args)
        if args.run and args.label:
            # 사용자가 자리를 비우거나 입력을 취소해도 분석 결과와 정답표를 먼저 보존한다.
            args.label = False
            analyze(path, args)
            args.label = True
            if not next(read(path, ['kind']), None):
                return
        analyze(path, args)
    except KeyboardInterrupt:
        p.exit(1, '입력을 중단했습니다. 원본 로그는 유지됩니다.\n')
    except (OSError, ValueError, EOFError, csv.Error, subprocess.SubprocessError) as exc:
        p.exit(1, f'확인 필요 | {exc}\n')


if __name__ == '__main__':
    main()
