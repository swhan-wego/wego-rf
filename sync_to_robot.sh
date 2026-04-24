#!/bin/bash
# sync_to_robot.sh — wego-rf 를 원격 로봇에 rsync
#
# 사용법:
#   ./sync_to_robot.sh              # 기본값으로 동기화
#   ./sync_to_robot.sh --dry-run    # 변경 내용만 확인 (실제 전송 안 함)

ROBOT_IP="192.168.0.85"
ROBOT_USER="wego"                          # 로봇 계정명 (필요 시 변경)
ROBOT_DIR="~/wego-rf"
LOCAL_DIR="$(cd "$(dirname "$0")" && pwd)" # 스크립트가 있는 폴더

EXTRA_ARGS=""
if [[ "$1" == "--dry-run" ]]; then
    EXTRA_ARGS="--dry-run"
    echo "[dry-run] 실제 전송은 하지 않습니다."
fi

echo "→ ${ROBOT_USER}@${ROBOT_IP}:${ROBOT_DIR}"
echo ""

rsync -avz --progress \
    --delete \
    $EXTRA_ARGS \
    --exclude '.git/' \
    --exclude '__pycache__/' \
    --exclude '*.pyc' \
    --exclude '*.pyo' \
    --exclude '*.egg-info/' \
    --exclude '.pytest_cache/' \
    --exclude 'build/' \
    --exclude 'install/' \
    --exclude 'log/' \
    --exclude 'src/lora_transponder/config/transponder.yaml' \
    --exclude 'src/lora_util/lora_dongle.yaml' \
    --exclude 'src/lora_survey/gateway_config.json' \
    --exclude 'src/ble_survey/ble_survey_config.json' \
    --exclude 'src/beacon_scanner/build/' \
    --exclude 'tools/' \
    "${LOCAL_DIR}/" \
    "${ROBOT_USER}@${ROBOT_IP}:${ROBOT_DIR}/"

if [[ $? -eq 0 ]]; then
    echo ""
    echo "동기화 완료."
else
    echo ""
    echo "오류 발생. SSH 연결 및 계정명을 확인하세요."
    echo "  계정명 변경: ROBOT_USER 변수 수정"
    exit 1
fi
