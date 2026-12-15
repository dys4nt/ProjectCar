#!/bin/zsh -f
# macOS에서 한 줄을 편집한 뒤 Enter로 한 번에 전송한다.
emulate -L zsh
zmodload zsh/system || exit 1
zmodload zsh/zle || exit 1

port=${1:-/dev/cu.CAR-18-2}
if [[ ! -c $port ]]; then
  print -u2 -- "포트를 찾지 못했습니다. ls /dev/cu.* 로 확인하세요."
  exit 1
fi
if lsof -t "$port" >/dev/null 2>&1; then
  print -u2 -- "$port 사용 중입니다. screen이나 시리얼 모니터를 종료한 뒤 다시 실행하세요."
  exit 1
fi
exec 3<>"$port" || exit 1
stty raw 9600 cs8 -cstopb -parenb -echo -ixon -ixoff -crtscts <&3 || exit 1

# 수신 중에도 작성 중인 명령과 커서를 유지한다.
pending=''
receive_serial() {
  local chunk
  if ! sysread -i 3 -s 512 chunk; then
    zle -I
    print -u2 -- "시리얼 연결이 끊겼습니다."
    zle send-break
    return
  fi
  pending+=${chunk//$'\r'/}
  if [[ $pending == *$'\n'* ]]; then
    zle -I
    print -r -- "${pending%$'\n'*}"
    pending=${pending##*$'\n'}
  fi
}
zle -F 3 receive_serial
print -r -- "$port 연결됨 (9600 baud). Enter로 전송, :q로 종료. 종료해도 차량은 멈추지 않습니다."
while true; do
  line=''
  vared -e -p 'car> ' line || break
  [[ $line == :q ]] && break
  [[ -z $line ]] && continue
  if [[ $line == *[^\ -~]* ]]; then
    print -u2 -- "영문 입력으로 전환해 한 줄씩 입력하세요."
    continue
  fi
  # 로그 송신 중에도 보드가 먼저 수신 대기로 전환하도록 빈 줄을 보낸다.
  case ${line:l} in
    stop|start|p|d|abort) print -rn -- $'\n\n\n\n\n\n\n\n' >&3 || break ;;
  esac
  print -r -- "$line" >&3 || break
done
zle -F 3
exec 3>&-
