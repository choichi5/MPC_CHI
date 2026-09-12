function scen = acc_scenario(name, Ts)
%ACC_SCENARIO  선행차 주행 시나리오(가속도 프로파일 + 초기조건)를 만든다.
%
%   scen = ACC_SCENARIO(name, Ts)
%     name : 'main' | 'brake' | 'brake2'
%     scen : .t   시간벡터
%            .ap  선행차 가속도 [m/s^2]  (제어기에는 '측정 외란 v' 로 들어간다)
%            .vf0 내차 초기속도, .vp0 선행차 초기속도, .dd0 초기 차간거리오차
%
%   시나리오는 전부 "내차와 선행차가 같은 속도로 달리다가 선행차가 뭔가 한다"
%   구조다. 초기 dd0 를 주면 차간거리가 어긋난 상태에서 시작한다.
%
%   See also ACC_SIMULATE.

if nargin < 2, Ts = 0.1; end

switch lower(name)
    % --- 일상 주행 : 제약이 몇 번 활성화되는 정도의 가감속 -----------------
    case 'main'
        t  = (0:Ts:60)';
        ap = zeros(size(t));
        ap(t>=10 & t<15) =  1.0;    % 선행차 가속 20 → 25 m/s
        ap(t>=25 & t<31) = -0.5;    % 선행차 감속 25 → 22 m/s
        ap(t>=45 & t<50) =  0.5;    % 재가속
        scen = pack(t, ap, 20, 20, 5, name);   % 차간거리가 5 m 벌어진 상태로 시작

    % --- 급제동 : 하드 제약이 infeasible 이 되는 상황 ----------------------
    case 'brake'
        t  = (0:Ts:30)';
        ap = zeros(size(t));
        ap(t>=5 & t<8) = -3.0;      % 3초간 -3 m/s^2
        scen = pack(t, ap, 20, 20, 0, name);

    % --- 중간 제동 : umin 값의 적정성을 가르는 상황 ------------------------
    case 'brake2'
        t  = (0:Ts:30)';
        ap = zeros(size(t));
        ap(t>=5 & t<9) = -1.5;      % 4초간 -1.5 m/s^2
        scen = pack(t, ap, 20, 20, 0, name);

    otherwise
        error('acc_scenario:unknown', '알 수 없는 시나리오: %s', name);
end
end

function s = pack(t, ap, vf0, vp0, dd0, name)
s = struct('t',t, 'ap',ap, 'vf0',vf0, 'vp0',vp0, 'dd0',dd0, 'name',name);
end
