#!/bin/bash
set -e

# 현재 스크립트가 있는 폴더로 이동
cd "$(dirname "$0")"

# 프로젝트 전용 가상환경 생성
python3 -m venv .venv

# 가상환경 활성화
source .venv/bin/activate

# 필요한 패키지 설치
python -m pip install -r requirements.txt

# 설치 상태 확인
python -m pip check
python -c "import numpy, serial, smbus2"

echo "Node C 환경 설정 완료"