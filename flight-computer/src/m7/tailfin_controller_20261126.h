#pragma once
#include <cmath>

// Port of tailfincontrol_sim.slx chart_14 / controller_code.m, 2026-11-21.
// Pure math: no Arduino dependencies. All controller inputs use simulation NED
// and body X=nose, Y=IMU X, Z=IMU Y. SI units except Euler/PWM conversion helpers.
// 계산 흐름: 현재 자세 -> 목표와의 회전 오차 -> 동압별 gain -> 요구 토크 -> 핀 각도.
// 2026-11-26 새 gain schedule과 실제 핀 배치각을 반영했다.
// 서보 하드웨어 호출은 main_m7.cpp에서 담당한다.
namespace tailfin {
// Arduino defines PI as a macro; use a distinct name in this standalone header.
constexpr float PI_F = 3.14159265358979323846f;
constexpr float RAD = PI_F / 180.0f;
// 기본 계산 주기 10ms(100Hz). 실제 M7에서는 loop에서 측정한 dt를 전달한다.
constexpr float TS = 0.01f;
constexpr float LIMIT = 20.0f * RAD;
// gain 표의 열: 동압 50/150/400/1000/1700Pa. 행: 기체 roll/pitch/yaw 축.
// 각 표는 MATLAB의 기본 gain × configure_gain_schedule (1).m의 배율이다.
// Kp: N·m/rad, Ki: N·m/(rad·s), Kd: N·m/(rad/s).
constexpr float KNOTS[5] = {50, 150, 400, 1000, 1700};
constexpr float KP[3][5] = {
    {0.08f*0.75000f, 0.08f*0.75000f, 0.08f*3.00625f, 0.08f*0.75000f, 0.08f*2.35250f},
    {1.0f*1.2230f, 1.0f*2.0791f, 1.0f*1.7788f, 1.0f*3.5180f, 1.0f*1.2478f},
    {1.0f*1.2230f, 1.0f*2.0791f, 1.0f*1.7788f, 1.0f*3.5180f, 1.0f*1.2478f}};
constexpr float KI[3][5] = {
    {0.012f*0.0f, 0.012f*0.0f, 0.012f*0.0f, 0.012f*1.02500f, 0.012f*1.1083333f},
    {0.08f*6.9193f, 0.08f*5.2141f, 0.08f*9.3828f, 0.08f*14.1587f, 0.08f*21.1334f},
    {0.08f*6.9193f, 0.08f*5.2141f, 0.08f*9.3828f, 0.08f*14.1587f, 0.08f*21.1334f}};
constexpr float KD[3][5] = {
    {0.045f*0.8888889f, 0.045f*0.8755556f, 0.045f*1.3466667f, 0.045f*1.0911111f, 0.045f*1.7688889f},
    {1.0f*2.2078f, 1.0f*0.0730f, 1.0f*1.6796f, 1.0f*3.2607f, 1.0f*2.5257f},
    {1.0f*2.2078f, 1.0f*0.0730f, 1.0f*1.6796f, 1.0f*3.2607f, 1.0f*2.5257f}};
// 스칼라 성분을 먼저 저장: (w,x,y,z). 기본값 (1,0,0,0)은 회전 없음.
struct Quaternion { float w=1, x=0, y=0, z=0; };
inline float clamp(float v,float lo,float hi) { return v<lo?lo:(v>hi?hi:v); }
// 쿼터니언 곱 a*b: 오른쪽 b의 회전을 먼저 적용한 뒤 a를 적용한다.
// 곱셈 순서를 바꾸면 일반적으로 다른 자세가 된다.
inline Quaternion multiply(const Quaternion& a,const Quaternion& b) {
    return {a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,
            a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,
            a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,
            a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};
}
// 길이가 1인 단위 쿼터니언으로 보정한다. NaN/무한대/영벡터는 사용하지 않는다.
inline bool normalize(Quaternion& q) {
    float n=std::sqrt(q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z);
    if (!std::isfinite(n) || n<1e-6f) return false;
    q.w/=n; q.x/=n; q.y/=n; q.z/=n; return true;
}
// IMU Euler 입력은 도(deg). q= qZ(yaw)*qY(pitch)*qX(roll) 순서로 변환한다.
// 쿼터니언 식에 반각이 들어가므로 각도에 RAD/2를 곱한다. 새 센서 융합은 아니다.
inline Quaternion eulerDegrees(float roll,float pitch,float yaw) {
    float cr=std::cos(roll*RAD/2),sr=std::sin(roll*RAD/2);
    float cp=std::cos(pitch*RAD/2),sp=std::sin(pitch*RAD/2);
    float cy=std::cos(yaw*RAD/2),sy=std::sin(yaw*RAD/2);
    return {cr*cp*cy+sr*sp*sy,sr*cp*cy-cr*sp*sy,
            cr*sp*cy+sr*cp*sy,cr*cp*sy-sr*sp*cy};
}
// 2026-11-26 실제 장착: IMU 인쇄 +Z는 꼬리 방향. "장착 좌표계"는 IMU를 +X축 중심으로
// 180도 돌린 좌표계다: 장착 X=IMU X, 장착 Y=-IMU Y, 장착 Z=-IMU Z=기수.
// 핀 방위각(+X에서 30도, 기수에서 볼 때 반시계)은 이 장착 좌표계 기준이다.
//
// EBIMU 출력 규약: 자이로는 인쇄 축의 오른손 법칙(데이터시트 4-3)이다. 2026-11-26 시험 로그의
// 각속도와 일치하는 자세는 Rz(-yaw)*Ry(-pitch)*Rx(roll)이므로 pitch/yaw 부호를 뒤집는다.
// 반환값은 장착 좌표계 벡터를 전역(Z=위)으로 보내는 자세. 기수가 위(roll=180,pitch=0)이고
// yaw=0이면 단위 쿼터니언이다. yaw=0 방위를 롤 목표로 쓰는 기존 동작은 유지한다.
inline Quaternion mountedAttitude(float roll,float pitch,float yaw) {
    const Quaternion sensorFromMounted={0,1,0,0}; // X축 180도
    return multiply(eulerDegrees(roll,-pitch,-yaw),sensorFromMounted);
}
// 같은 장착 회전을 각속도에 적용한다(deg/s, IMU 인쇄 축 -> 장착 좌표계).
inline void mountedGyro(const float sensor[3],float mounted[3]) {
    mounted[0]=sensor[0]; mounted[1]=-sensor[1]; mounted[2]=-sensor[2];
}
// 아래 두 함수의 입력은 장착 좌표계(+Z=기수)이며 IMU 원시값이 아니다.
// R_NED_ENU=[[0,1,0],[1,0,0],[0,0,-1]].
// R_IMU_SIM=[[0,1,0],[0,0,1],[1,0,0]] (SIM x=장착 z,y=장착 x,z=장착 y).
// 시뮬레이션은 전역 NED, 기체 X=기수이므로 전역 축과 기체 축을 모두 변환한다.
// 이 정의에서 장착 Euler [0,0,0]은 목표 수직 자세, [-5,0,0]은 모델 pitch 85도다.
inline Quaternion imuToSimulation(const Quaternion& qImu) {
    const Quaternion nedFromEnu={0,.7071067811865475f,.7071067811865475f,0};
    const Quaternion imuFromSim={.5f,-.5f,-.5f,-.5f};
    return multiply(multiply(nedFromEnu,qImu),imuFromSim);
}
// 자이로는 센서에 붙은 축 기준 각속도다. 전역 가속도 ENU와 혼동하지 않는다.
// 축 순서를 [gz,gx,gy]로 맞추고 deg/s -> rad/s로 바꿔 PID D항에 전달한다.
inline void gyroToSimulation(const float dps[3],float radps[3]) {
    radps[0]=dps[2]*RAD; radps[1]=dps[0]*RAD; radps[2]=dps[1]*RAD;
}
// 기존 UKF의 수직 속도로 동압 qbar=0.5*rho*vz^2를 근사한다.
// rho=1.225*exp(-h/8500): 모델과 같은 고도별 밀도 식, h는 0 이상으로 제한.
// 정압(hPa)이 아닌 동압(Pa)이며 바람·수평 속도를 포함한 대기속도 실측값은 아니다.
inline float verticalPressureEstimate(float altitudeM,float upwardMps) {
    if (!std::isfinite(altitudeM)||!std::isfinite(upwardMps)) return NAN;
    const float h=altitudeM>0?altitudeM:0;
    return .5f*1.225f*std::exp(-h/8500.0f)*upwardMps*upwardMps;
}
// 한 주기의 계산 결과. errorQuaternion은 회전 오차, error는 PID용 3축 오차다.
// demand는 토크(N·m), command는 네 핀의 명령 각도(rad), kp/ki/kd는 보간된 gain.
// attitudeValid는 수학적 쿼터니언 유효성이고, 최신 센서 여부까지 의미하지 않는다.
// enabled=false이면 command는 0으로 남아 PWM 변환 시 중립이 된다.
struct Result {
    Quaternion attitude;
    Quaternion errorQuaternion; // conjugate(current) * target, shortest rotation
    float kp[3]={0,0,0}, ki[3]={0,0,0}, kd[3]={0,0,0};
    float error[3]={0,0,0};
    float demand[3]={0,0,0}; // N*m
    float command[4]={0,0,0,0}; // nominal commanded fin angle, radians
    bool attitudeValid=false, enabled=false, saturated=false;
};
class Controller {
    // 주기 사이에 유지되는 축별 오차 적분값. 비활성화 때 reset()으로 지운다.
    float integral_[3]={0,0,0};
    float azimuthCos_[4]={0,0,0,0}, azimuthSin_[4]={0,0,0,0};
    bool geometryValid_=false;
public:
    // +IMU X (=SIM Y)에서 +IMU Y (=SIM Z) 쪽으로 잰 핀 0의 방위각(deg).
    // 핀 1/2/3은 각각 +90/+180/+270도. 삼각함수는 생성 시 한 번만 계산한다.
    explicit Controller(float azimuthOffsetDeg) {
        if (!std::isfinite(azimuthOffsetDeg)) return;
        const float phi=std::fmod(azimuthOffsetDeg,360.0f)*RAD;
        const float c=std::cos(phi),s=std::sin(phi);
        azimuthCos_[0]=c; azimuthCos_[1]=-s; azimuthCos_[2]=-c; azimuthCos_[3]=s;
        azimuthSin_[0]=s; azimuthSin_[1]=c; azimuthSin_[2]=-s; azimuthSin_[3]=-c;
        geometryValid_=true;
    }
    void reset() { for (float& v:integral_) v=0; }
    const float* integral() const { return integral_; }
    // q: 시뮬레이션 좌표계 자세, rate: 기체 각속도(rad/s), qbar: 동압(Pa).
    // scheduled=true는 gain 보간, false는 원래 고정 PID(대조 시험용).
    // main_m7.cpp는 true를 전달한다. dt의 단위는 초다.
    Result step(Quaternion q,const float rate[3],float qbar,bool enabled,
                bool scheduled=true,float dt=TS) {
        Result out;
        out.attitudeValid=normalize(q); out.attitude=q;
        if (!out.attitudeValid) { reset(); return out; }
        // 모델 목표 Euler [roll=0,pitch=90,yaw=0]: 기수 수직 + 방위(yaw) 0. 롤 각도 제어 포함.
        // 원래 식 q_error=inverse(q)*target을 그대로 error=2*q_error.xyz로 쓰면 방위 오차 ψ가
        // 기울기 보정 방향을 ψ/2 돌리고 크기를 cos(ψ/2)로 줄인다(ψ=150도면 75도 회전).
        // 그래서 같은 목표를 두 성분으로 나눠 쓴다(2026-11-26):
        //  - 기울기(SIM Y/Z): 현재 기수 축을 수직으로 보내는 최단 회전(swing). 방위와 무관.
        //  - 롤(SIM X): 전체 오차 q_error의 길이축 회전 성분(twist). 기울기 0이면 원래 식과 같다.
        // u: 기체 좌표로 본 NED 위쪽 (0,0,-1) = R(q)^T*(0,0,-1).
        const float ux=-2*(q.x*q.z-q.w*q.y), uy=-2*(q.y*q.z+q.w*q.x), uz=-(1-2*(q.x*q.x+q.y*q.y));
        // 기수 (1,0,0)에서 u로 가는 반각 쿼터니언: w=1+cos, v=(1,0,0)x(u)=(0,-uz,uy).
        Quaternion swing={1+ux,0,-uz,uy};
        if (!normalize(swing)) swing={0,0,1,0}; // 기수가 정확히 아래: 임의의 축으로 180도
        const Quaternion target={.7071067811865475f,0,.7071067811865475f,0};
        const Quaternion full=multiply({q.w,-q.x,-q.y,-q.z},target);
        // twist = full의 (w,x)만 남겨 정규화. 짧은 회전을 위해 w>=0 쪽을 쓴다.
        float tw=full.w, tx=full.x;
        const float tn=std::sqrt(tw*tw+tx*tx);
        if (tn>1e-6f) { tw/=tn; tx/=tn; if (tw<0) { tw=-tw; tx=-tx; } } else { tw=1; tx=0; }
        out.errorQuaternion={swing.w*tw,swing.w*tx,swing.y,swing.z}; // 진단용 근사
        // 모델 그대로 error=2*q.xyz. 작은 오차에서는 rad 각도에 가깝다.
        // 5도 오차라면 2*sin(2.5도) ≈ 0.08724.
        out.error[0]=2*tx; out.error[1]=2*swing.y; out.error[2]=2*swing.z;
        bool ratesOK=true; for (int a=0;a<3;++a) ratesOK &= std::isfinite(rate[a]);
        // Added firmware guards; nominal simulation parity uses dt=0.01.
        // 동압 50Pa 미만/비활성/비정상 입력/30ms 초과 지연이면 적분을 지우고 종료.
        // 유효하지 않은 이전 명령을 유지하지 않고 핀 각도 0(중립)을 반환한다.
        if (!geometryValid_ || !enabled || !ratesOK || !std::isfinite(qbar) || qbar<50 ||
            !std::isfinite(dt) || dt<=0 || dt>0.03f) { reset(); return out; }
        // gain 선택에만 동압 범위를 제한한다. 구간 밖에서는 끝 gain을 유지한다.
        // 아래 핀 할당식의 K에는 원래 qbar를 사용하므로 gain clamp와 구분한다.
        float p=clamp(qbar,KNOTS[0],KNOTS[4]); int seg=0;
        while (seg<3 && p>KNOTS[seg+1]) ++seg;
        // 구간 내 비율 f: 아래 knot에서 0, 위 knot에서 1. 예: 275Pa는 150~400의 0.5.
        float f=(p-KNOTS[seg])/(KNOTS[seg+1]-KNOTS[seg]);
        const float baseP[3]={.08f,1,1},baseI[3]={.012f,.08f,.08f},baseD[3]={.045f,1,1};
        float candidate[3];
        for (int a=0;a<3;++a) {
            // 축마다 Kp/Ki/Kd를 각각 선형 보간: (1-f)*아래 gain + f*위 gain.
            float kp=scheduled?(1-f)*KP[a][seg]+f*KP[a][seg+1]:baseP[a];
            float ki=scheduled?(1-f)*KI[a][seg]+f*KI[a][seg+1]:baseI[a];
            float kd=scheduled?(1-f)*KD[a][seg]+f*KD[a][seg+1]:baseD[a];
            out.kp[a]=kp; out.ki[a]=ki; out.kd[a]=kd;
            // 이번 주기 적분 후보 I+error*dt를 ±0.25로 제한한다.
            // 실제 저장은 아래 포화 검사 후 수행한다(anti-windup).
            candidate[a]=clamp(integral_[a]+dt*out.error[a],-.25f,.25f);
            // 요구 토크 = P(자세 오차) + I(누적 오차) - D(현재 각속도).
            // D항은 오차 수치 미분이 아니라 모델과 동일한 자이로 감쇠 피드백이다.
            out.demand[a]=kp*out.error[a]+ki*candidate[a]-kd*rate[a];
        }
        // 모델의 핀 유효 계수: 동압 × 핀 면적 0.004m² × CN_delta 2.2.
        // 토크 -> 핀 각도 변환에는 flap_radius=0.09m, tail_arm=0.45m를 사용한다.
        const float K=qbar*.004f*2.2f;
        // 실제 핀 방위각을 사용한다. 현재 D3/D4/D5/D6 = 30/120/210/300도.
        // c=(.866,-.5,-.866,.5), s=(.5,.866,-.5,-.866).
        // IMU 자세/자이로나 목표 자세에 30도를 더하지 않는다(중복 보정 방지).
        float maxCmd=0;
        for (int i=0;i<4;++i) {
            // roll 토크는 네 핀에 공통 분배, pitch/yaw 토크는 배치각에 따라 분배.
            out.command[i]=out.demand[0]/(4*K*.090f)
                +azimuthCos_[i]*out.demand[1]/(2*K*.45f)
                +azimuthSin_[i]*out.demand[2]/(2*K*.45f);
            if (!std::isfinite(out.command[i])) { reset(); return Result{}; }
            if (std::fabs(out.command[i])>maxCmd) maxCmd=std::fabs(out.command[i]);
        }
        // 어느 핀이라도 ±20도를 넘으면 네 명령을 같은 비율로 줄인다.
        // 각 핀을 따로 잘라내는 방식보다 원래 토크 배분 비율을 유지한다.
        float scale=maxCmd>LIMIT?maxCmd/LIMIT:1;
        out.saturated=scale>1;
        for (float& v:out.command) v/=scale;
        // 포화되지 않았을 때만 적분 후보를 저장한다. 포화 중 적분 누적을 막는다.
        if (!out.saturated) for (int a=0;a<3;++a) integral_[a]=candidate[a];
        out.enabled=true; return out;
    }
};
// 핀 명령(rad) -> 도 -> 서보 펄스 폭(us). direction은 채널별 링크 방향 ±1.
// neutral + direction*command_deg/degPerUs; 이후 전기적 펄스 범위를 제한한다.
// 예: 중립 1500us, +20도, 0.0653deg/us이면 약 1806us.
// 서보의 50Hz 펄스 반복은 Servo 라이브러리가 담당하며 이 함수는 폭만 계산한다.
inline int commandToPulse(float radians,int neutral,int direction,float degPerUs,
                          int minUs=1000,int maxUs=2000) {
    if (!std::isfinite(radians)||!std::isfinite(degPerUs)||degPerUs<=0||
        (direction!=1&&direction!=-1)) return neutral;
    float us=neutral+direction*clamp(radians,-LIMIT,LIMIT)/RAD/degPerUs;
    return static_cast<int>(std::lround(clamp(us,float(minUs),float(maxUs))));
}
} // namespace tailfin
