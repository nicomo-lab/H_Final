# 휴대폰 핫스팟으로 Pi와 노트북 연결하기

유선(LAN) 대신 Raspberry Pi 5와 노트북을 같은 휴대폰 핫스팟에 붙여서 업로드·실행·기록 다운로드를 합니다.
유선 설정(192.168.137.2)은 그대로 두므로 언제든 케이블로 돌아갈 수 있습니다.

## 0. 근거와 아직 확인 안 된 것

- 근거: QNX SDP의 이미지 생성 스크립트(`qnx800\host\common\mkqnximage`)를 보면 Pi 5의 Wi-Fi 장치는 `bcm0`입니다.
  부팅 때 SD카드 부트 파티션의 `wpa_supplicant.conf`가 기존 설정보다 새 파일이면 그걸로 덮어쓰고,
  `wpa_supplicant`를 그 설정으로 띄웁니다(`copy_settings.sh`, `start_net.sh`).
- 아직 확인 안 됨: 우리가 쓰는 quickstart 이미지가 이 스크립트와 똑같이 동작하는지는 실제 보드에서 확인하지 않았습니다.
  아래 1단계 명령으로 먼저 확인합니다.
- 주의: 같은 스크립트에서 `/data/var/etc/settings/network`의 `IP_ADDR`가 `dhcp`가 아니면(고정 IP면)
  DHCP 클라이언트(`dhcpcd`)를 아예 띄우지 않습니다. 그러면 Wi-Fi에 붙어도 핫스팟에서 IP를 못 받습니다.

## 1. Pi 상태 확인 (지금처럼 유선으로 SSH 접속해서)

```sh
cat /data/var/etc/settings/network
ifconfig bcm0
pidin ar | grep -e dhcpcd -e wpa_supplicant
```

- `ifconfig bcm0`에 장치가 안 나오면: 이미지에 Wi-Fi 드라이버가 안 올라온 것입니다. 여기서 멈추고 결과를 공유하세요.
- `IP_ADDR=dhcp` 이고 `dhcpcd`가 떠 있으면: 2단계로 진행.
- `IP_ADDR=192.168.137.2/24` 같은 고정 값이면: Wi-Fi 쪽 IP를 받는 방법을 따로 정해야 합니다. 결과를 공유하세요.

## 2. 휴대폰 핫스팟 준비

- 핫스팟 이름(SSID)과 비밀번호를 확인합니다. 비밀번호는 8~63자 영문/숫자/기호.
- iPhone이면 개인용 핫스팟의 "호환성 최대화"를 켜는 것을 권장합니다(2.4GHz로 고정). 5GHz에서 안 되는지는 확인하지 않았습니다.
- 이름에 한글이나 iPhone 기본 이름의 `’`가 있어도 3단계 도구가 그대로 처리합니다.

## 3. Pi에 Wi-Fi 설정 넣기 (SD카드)

1. Pi 전원을 끄고 SD카드를 노트북에 꽂습니다. `config.txt`, `qnx_sdp.ifs`가 보이는 드라이브가 부트 파티션입니다.
2. `Pi Wi-Fi Setup.cmd` 실행 → 드라이브 문자(예: `E:`), 핫스팟 이름, 비밀번호 입력.
   SD카드에 `wpa_supplicant.conf`가 생깁니다(비밀번호가 들어 있으므로 프로젝트 폴더나 GitHub에는 저장되지 않음).
3. SD카드를 안전하게 꺼내 Pi에 꽂고, 휴대폰 핫스팟을 켠 상태에서 Pi 전원을 켭니다.
4. (유선이 연결돼 있으면) SSH로 `ifconfig bcm0` → `inet 172.20.10.x` 같은 주소가 보이면 성공입니다.
   (iPhone 핫스팟은 보통 172.20.10.x, 안드로이드는 기종마다 다릅니다.)

## 4. 노트북 연결과 Pi 주소 찾기

1. 노트북 Wi-Fi를 같은 핫스팟에 연결합니다.
2. `Find Pi.cmd` 실행. 노트북이 붙어 있는 네트워크를 훑어서 Pi를 찾습니다.
   - SSH 호스트 키가 유선 때 저장된 Pi의 키와 같은 장치만 Pi로 인정합니다(다른 사람 폰·노트북을 잘못 잡지 않음).
   - 찾으면 주소를 `tools\pi_host.txt`에 저장하고, `known_hosts`에도 같은 키로 등록합니다.
   - `Fetch Lane Run.cmd`, `Camera Preview.cmd`는 이 주소를 자동으로 씁니다.
   - 한 번이라도 유선으로 접속해서 `known_hosts`에 Pi 키가 있어야 합니다.
3. 핫스팟을 껐다 켜면 Pi 주소가 바뀔 수 있습니다. 연결이 안 되면 `Find Pi.cmd`를 다시 실행하세요.
4. 다시 유선으로 돌아가면 `Find Pi.cmd`를 한 번 실행하면 192.168.137.2로 돌아갑니다
   (또는 `tools\pi_host.txt` 삭제).

## 5. QNX IDE(Momentics) 대상 바꾸기

IDE는 Pi의 qconn(포트 8000)으로 업로드·실행합니다. 지금 실행 설정들은 이름이 `192.168.137.2`인 대상을 씁니다.

- 런치바의 대상 목록에서 새 QNX 대상을 추가하고 주소에 `Find Pi.cmd`가 알려준 IP를 넣습니다(예: 이름 `Pi Wi-Fi`).
- 실행할 때 런치바에서 대상을 `Pi Wi-Fi`로 고르면 됩니다. 유선 대상은 그대로 남겨 둡니다.
- `Find Pi.cmd` 마지막 줄에 `qconn port 8000: open`이 나와야 IDE가 붙을 수 있습니다.

## 참고

- 카메라 미리보기는 압축 없는 영상을 SSH로 받기 때문에 핫스팟에서는 유선보다 끊기거나 느릴 수 있습니다(측정 안 함).
- 수동으로 주소를 지정하려면: PowerShell에서 `$env:RASPBOT_PI_HOST="172.20.10.5"` 후 도구 실행, 또는 `Find Pi.cmd 172.20.10.5`.
