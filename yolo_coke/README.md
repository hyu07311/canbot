# 코카콜라 캔 검출 모델 (YOLO26n → TensorRT FP16, Jetson Orin Nano)

시연 로봇이 쓰레기(캔)를 찾을 때 쓰는 YOLO 모델. 기본 COCO 모델(yolo26n)은 캔 클래스가 없어 `cup` · `bottle` 로
들쭉날쭉 잡혀서(점수 0.1~0.3), 코카콜라 캔 데이터로 직접 학습했다 (2026-11-29).

| 항목 | 내용 |
|---|---|
| 데이터 | Roboflow Universe [coca cola v1](https://universe.roboflow.com/training-5hycg/coca-cola-obpxr/dataset/1) (MIT), 클래스 1개 `Coca-Cola` — 대부분 빨간 코카콜라 캔 |
| 분할 | 학습 868장(박스 1570) / 검증 174장(337) / 테스트 142장(309), 모두 640×640 |
| 모델 | YOLO26n, COCO 사전학습 가중치에서 시작 |
| 학습 | 640, batch 8, workers 2 (batch 16 은 Orin 메모리 부족으로 강제 종료), 최대 100 에폭 · patience 20 |
| 결과 | 62 에폭에서 조기 종료 (최고 42 에폭), 38분 (Jetson Orin Nano Super) |

> ⚠ 이 모델은 **코카콜라 캔** 전용이다. 다른 캔(예: 검은 펩시 캔)은 잘 못 찾는다 → 시연에는 빨간 코카콜라 캔 사용.

## 성능 (학습에 쓰지 않은 테스트 세트)

![PyTorch vs TensorRT](pytorch_vs_tensorrt.png)

| | PyTorch `best.pt` | **TensorRT FP16 `best.engine`** |
|---|---|---|
| mAP50 | 0.946 | **0.939** |
| mAP50-95 | 0.792 | 0.786 |
| Precision / Recall | 0.916 / 0.877 | 0.947 / 0.864 |
| 추론 (batch 1, 640) | 36.3 ms | **10.8 ms (×3.4)** |
| 전처리 + 추론 + 후처리 | 41.7 ms | 19.0 ms |

실제 D435i 영상 (손목 카메라, 2026-11-29): `Coca-Cola 0.92 / 0.26 m`, `0.88 / 0.31 m` (뎁스 거리).

### 학습 곡선 · 지표
| 학습 곡선 | PR 곡선 (테스트) | 혼동 행렬 (테스트) |
|---|---|---|
| ![results](train_results/results.png) | ![PR](test_results/BoxPR_curve.png) | ![CM](test_results/confusion_matrix_normalized.png) |

| 테스트 예측 | 테스트 정답 |
|---|---|
| ![pred](test_results/val_batch0_pred.jpg) | ![labels](test_results/val_batch0_labels.jpg) |

## 파일
| 경로 | 내용 |
|---|---|
| `train_coke.py` · `coke_data.yaml` | 학습 스크립트 · 데이터 설정 (`path:` 를 데이터 압축 해제 위치로) |
| `weights/best.pt` | 학습된 가중치 (PyTorch) |
| `weights/best.onnx` | ONNX (TensorRT 변환 중간 산출물) |
| `train_results/` | 학습 곡선 · 지표 그래프 · `results.csv` (에폭별) · `args.yaml` (학습 설정) · 학습/검증 배치 이미지 |
| `test_results/` | 테스트 세트 PR/F1/P/R 곡선 · 혼동 행렬 · 예측 vs 정답 |
| `train_summary.log` · `export_tensorrt.log` | 학습 · 변환 로그 요약 |
| `DATASET_README.roboflow.txt` | 데이터셋 출처 · 라이선스 |

TensorRT 엔진(`best.engine`)은 **만든 기기 전용**이라 저장소에 넣지 않는다. Orin 에서 직접 만든다:

```bash
# 학습 (약 40분)
cd ~/yolo && python3 train_coke.py
# TensorRT FP16 변환 (약 9분) → ~/yolo/coke_yolo26n.engine 로 복사해 사용
cd ~/yolo/runs/coke_yolo26n/weights && YOLO_OFFLINE=1 python3 -c "from ultralytics import YOLO; YOLO('best.pt').export(format='engine', half=True, imgsz=640, device=0)"
cp best.engine ~/yolo/coke_yolo26n.engine
```

## 시연에 연결된 곳
- `pick&place/omx_cola_grasp/launch/system.launch.py`: 기본 `model_path:=~/yolo/coke_yolo26n.engine`, `target_class:=Coca-Cola`, `conf 0.25`
- `pick_place`: 캔 = 이 모델, 흰 받침대 = COCO `yolo26n.engine` (새 모델은 1종이라 받침대를 모름)
- `slam_nav2/camera_check.sh`: 카메라 · YOLO · 뎁스 · 라이다 점검 화면 (이 모델 사용)
