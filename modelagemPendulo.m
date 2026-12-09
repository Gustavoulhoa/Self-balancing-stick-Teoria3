%% =====================================================================
%  SIMULACAO DO PENDULO INVERTIDO COM RODA DE REACAO
%  Bancada: haste + roda de reacao, motor Nidec 24H055M020 (comando PFM),
%           LGT8F328P, MPU6050, filtro de Kalman 1D, PID modificado.
%
%  Reproduz o firmware (laco de 4 ms, Kalman, rateF, maquina de estados,
%  lei de controle em Hz/s integrada para Hz, deadband de 200 Hz,
%  quantizacao do Timer1) sobre o modelo nao linear de Euler-Lagrange do
%  artigo (secoes 2.3-2.6 e 3.3).
%
%  COMO USAR
%    - Cole TUDO no editor do MATLAB, salve como simulacao_pendulo.m e
%      aperte Run. Usa so MATLAB base (sem toolboxes). Tempo: ~10-60 s.
%    - Requer MATLAB R2018b ou mais novo (usa xline/yline).
%    - Gera 9 figuras (PNG 300 dpi em 'figuras_simulacao') e uma
%      tabela de indicadores no Command Window.
%    - Confira a SECAO 1: os itens marcados com [ASSUMIDO] NAO estao no
%      artigo/firmware e precisam ser trocados pelos valores medidos.
%
%  CONVENCOES (iguais ao firmware)
%    - Ang > 0 = haste inclinada para o lado positivo.
%    - 'wheel' > 0 = aceleracao positiva da roda empurra a haste para
%      Ang positivo (e o que o teste 't' do firmware confirma com motorSign).
%      No modelo do artigo isso equivale a phi_dot = -Kpfm*wheel.
% =====================================================================
clear; clc; close all;
tic;
salvarFiguras = true;                 % false = nao grava PNG
pastaFig      = 'figuras_simulacao';
if salvarFiguras && ~exist(pastaFig,'dir'), mkdir(pastaFig); end

set(groot,'defaultAxesFontSize',11,'defaultLineLineWidth',1.5, ...
    'defaultAxesXGrid','on','defaultAxesYGrid','on','defaultAxesBox','on');
cAz = [0.00 0.45 0.74];  cVm = [0.85 0.33 0.10];  cAm = [0.93 0.69 0.13];
cVd = [0.47 0.67 0.19];  cRx = [0.49 0.18 0.56];  cCz = [0.45 0.45 0.45];

%% ===================== 1. PARAMETROS =================================
% ---- Fisicos (artigo, secao 3.2) ----
g    = 9.81;          % m/s^2
M    = 0.228;         % kg, massa total
lc   = 0.1409;        % m, pivo -> centro de massa combinado
Mw   = 0.050;         % kg, roda
Rw   = 0.0625;        % m, raio da roda
Jw   = 0.5*Mw*Rw^2;   % kg m^2, roda como disco homogeneo
Kg   = M*g*lc;        % N m / rad, coeficiente gravitacional

% ---- Inercia da montagem [ASSUMIDO: estimativa por massas pontuais] ----
% roda (50 g a 17 cm do pivo) + motor/base (178 g no CG que fecha lc).
Mmot = 0.178;  Lw = 0.17;
lm   = (M*lc - Mw*Lw)/Mmot;             % CG do conjunto motor+base
Jrigid = Mw*Lw^2 + Mmot*lm^2 + Jw;      % <-- SUBSTITUA pelo valor do CAD/ensaio
Jp   = Jrigid - Jw;                     % convencao do artigo (coordenada relativa)

% ---- Atritos viscosos [ASSUMIDO: nao identificados] ----
bth  = 2e-4;          % N m s/rad, pivo
bw   = 1e-6;          % N m s/rad, eixo da roda

% ---- Motor + driver [ASSUMIDO] ----
Kpfm   = (2100*2*pi/60)/14000;  % rad/s por Hz de PFM (comentario do firmware: ~2100 rpm a 14 kHz)
tauM   = 0.003;       % s, constante de tempo do rastreio de velocidade do driver
tauMax = 0.030;       % N m, torque maximo do motor
Kmot   = Jw/tauM;     % ganho do laco de velocidade interno do driver [N m/(rad/s)]
FCPU   = 32e6;        % Hz, clock do LGT8F328P
qf     = @(f) (FCPU/8)./floor((FCPU/8)./floor(f));   % frequencia REAL gerada pelo Timer1 (prescaler 8)

% ---- Sensor (MPU6050) [ASSUMIDO] ----
rs        = 0.03;     % m, distancia pivo -> MPU6050 ao longo da haste
sigAcc    = 0.03;     % m/s^2, ruido do acelerometro (rms)
sigGyro   = 0.10;     % graus/s, ruido do giroscopio (rms)
gyroBiasR = 0.10;     % graus/s, bias residual apos a calibracao de boot
GYRO_LSB  = 65.5;     % LSB por graus/s (+-500 graus/s)  [firmware]
ACC_LSB   = 16384;    % LSB por g (+-2 g)

% ---- Firmware (copiados do codigo) ----
LOOP_US = 4000;  dtc = LOOP_US*1e-6;
FREQ_MIN = 200;  FREQ_MAX = 14000;  SPIN_RATE = 3000;
SPIN_DEG = 10;   LIE_DEG = 15;      FALL_DEG = 12;
ARM_DEG  = 1;    ARM_RATE = 20;     BRAKE_MIN = 0.8;
accMax   = 10000;  I_MAX = 3;  wheelBias = 0;  trimDeg = 0;
Kp0 = 7000;  Ki0 = 0;  Kd0 = 200;  Kw0 = 1.0;
R0  = 1.0;   Qang = 0.001;  Qbias = 0.003;     % Kalman
nsub = 4;    h = dtc/nsub;                      % passo de integracao da planta (1 ms, RK4)

%% ===================== 2. MODELO LINEARIZADO =========================
% x = [theta; theta_dot; phi_dot],  u = tau_m,  y = theta
A = [0,        1,        0;
     Kg/Jp,   -bth/Jp,   bw/Jp;
    -Kg/Jp,    bth/Jp,  -bw/Jw - bw/Jp];
B = [0; -1/Jp; 1/Jw + 1/Jp];
C = [1 0 0];  D = 0;
polos = eig(A);
pIdeal = sqrt(Kg/Jp);                           % modelo sem amortecimento
den = poly(A);  num = poly(A - B*C) + (D-1)*den;
num(abs(num) < 1e-9*max(abs(num))) = 0;  den(abs(den) < 1e-9*max(abs(den))) = 0;

KpEq = Kp0*Jw*Kpfm*180/pi;                      % rigidez equivalente do P [N m/rad]
fprintf('\n================ PARAMETROS DERIVADOS ================\n');
fprintf('Jw         = %.4e kg m^2\n', Jw);
fprintf('Kg = M g lc = %.4f N m/rad\n', Kg);
fprintf('J_rigid    = %.4e kg m^2   (limite M lc^2 = %.4e)\n', Jrigid, M*lc^2);
fprintf('Jp         = %.4e kg m^2   (limite inferior %.4e)\n', Jp, M*lc^2 - Jw);
fprintf('Polo instavel (ideal) = +-%.3f rad/s  -> tempo de duplicacao %.0f ms\n', pIdeal, 1e3*log(2)/pIdeal);
fprintf('Polos (com atrito)    = '); fprintf('%.4f  ', polos); fprintf('\n');
fprintf('Torque por Hz/s       = Jw*Kpfm = %.3e N m/(Hz/s)\n', Jw*Kpfm);
fprintf('Kp equivalente        = %.3f N m/rad  (precisa ser > Kg = %.3f)\n', KpEq, Kg);
fprintf('Aceleracao max (accMax) = %.4f N m  (limite do motor %.3f N m)\n', Jw*Kpfm*accMax, tauMax);

% ---- Figura 10: resultados numericos do modelo ----
fig = figure('Name','Fig10 Modelo numerico','Color','w','Position',[80 80 760 560]);
axis off;
s = sprintf('PARAMETROS\n  M = %.3f kg   lc = %.4f m   g = %.2f m/s^2\n  Jw = %.4e   Jp = %.4e kg m^2\n  Kg = %.4f N m/rad   bth = %.1e   bw = %.1e\n\n', ...
            M, lc, g, Jw, Jp, Kg, bth, bw);
s = [s sprintf('MODELO LINEARIZADO  x = [theta  theta_dot  phi_dot]''\n')];
s = [s sprintf('A = [%9.3f %9.3f %9.3f]\n    [%9.3f %9.3f %9.3f]\n    [%9.3f %9.3f %9.3f]\n', A.')];
s = [s sprintf('B = [%9.3f %9.3f %9.3f]''     C = [1 0 0]   D = 0\n\n', B)];
s = [s sprintf('G(s) = theta/tau  (com atrito)\n  num = [%s]\n  den = [%s]\n', num2str(num,'%.4g '), num2str(den,'%.4g '))];
s = [s sprintf('G(s) ideal = -1/(Jp s^2 - Kg) = %.2f/(s^2 - %.2f)\n\n', -1/Jp, Kg/Jp)];
s = [s sprintf('POLOS (autovalores de A)\n')];
s = [s sprintf('  %.4f %+.4fj\n', [real(polos) imag(polos)].')];
s = [s sprintf('  ideal: +%.3f, -%.3f, 0 rad/s\n', pIdeal, pIdeal)];
text(0.02,0.98,['RESULTADOS NUMERICOS DA MODELAGEM' newline newline s],'Units','normalized','VerticalAlignment','top','FontName','Courier New','FontSize',10,'Interpreter','none');
if salvarFiguras, print(fig,fullfile(pastaFig,'fig10_modelo_numerico'),'-dpng','-r300'); end

% ---- Figura 11: polos em malha aberta ----
fig = figure('Name','Fig11 Polos','Color','w','Position',[100 100 620 420]);
h1 = plot(real(polos),imag(polos),'x','Color',cVm,'MarkerSize',12,'LineWidth',2); hold on;
h2 = plot([pIdeal -pIdeal 0],[0 0 0],'o','Color',cAz,'MarkerSize',9,'LineWidth',1.5);
xline(0,'-','Color',cCz); yline(0,'-','Color',cCz);
xlabel('Parte real (rad/s)'); ylabel('Parte imaginária (rad/s)');
legend([h1 h2],{'Com atrito (assumido)','Ideal, sem atrito'},'Location','best');
title('Polos do modelo linearizado em malha aberta'); axis equal;
text(pIdeal,0.4,sprintf('+%.2f rad/s\n(instável)',pIdeal),'HorizontalAlignment','center','VerticalAlignment','bottom');
if salvarFiguras, print(fig,fullfile(pastaFig,'fig11_polos'),'-dpng','-r300'); end

%% ===================== 3. NAO LINEAR x LINEAR (malha aberta) =========
% Planta nao linear (Euler-Lagrange). Entrada: x, tau, d (perturbacao), h (1 = haste presa)
d3     = @(v,x,tau) [v; (tau - bw*x(3))/Jw - v(2)];
planta = @(x,tau,d,hd) d3((1-hd)*[x(2); (Kg*sin(x(1)) - bth*x(2) + bw*x(3) - tau + d)/Jp], x, tau);

th0s = [1 5 15];
tt   = linspace(0,0.5,200);
fig = figure('Name','Nao linear vs linear','Color','w','Position',[120 120 900 400]);
subplot(1,2,1); hold on; cor = [cAz; cAm; cVm];
for i = 1:numel(th0s)
    x0 = [th0s(i)*pi/180; 0; 0];
    [~,xn] = ode45(@(t,x) planta(x,0,0,0), tt, x0);
    xl = zeros(numel(tt),1);
    for k = 1:numel(tt), v = expm(A*tt(k))*x0; xl(k) = v(1); end
    plot(tt, xn(:,1)*180/pi, '-',  'Color', cor(i,:));
    plot(tt, xl*180/pi,      '--', 'Color', cor(i,:));
end
xlabel('Tempo (s)'); ylabel('\theta (°)'); title('Queda livre, \tau = 0');
legend('NL 1°','Lin 1°','NL 5°','Lin 5°','NL 15°','Lin 15°','Location','northwest');
subplot(1,2,2); hold on;
for i = 1:numel(th0s)
    x0 = [th0s(i)*pi/180; 0; 0];
    [~,xn] = ode45(@(t,x) planta(x,0,0,0), tt, x0);
    xl = zeros(numel(tt),1);
    for k = 1:numel(tt), v = expm(A*tt(k))*x0; xl(k) = v(1); end
    plot(tt, abs(xn(:,1)-xl)./abs(xn(:,1))*100, 'Color', cor(i,:));
end
set(gca,'YScale','log'); ylim([1e-3 1e3]);
xlabel('Tempo (s)'); ylabel('Erro relativo (%)'); title('Divergência linear vs não linear');
legend('1°','5°','15°','Location','southeast');
if salvarFiguras, print(fig,fullfile(pastaFig,'fig_nl_vs_linear'),'-dpng','-r300'); end

%% ===================== 4. ACIONAMENTO (PFM + motor) ==================
fig = figure('Name','Fig13 Acionamento','Color','w','Position',[140 140 960 700]);
% (a) quantizacao do Timer1
fc = (FREQ_MIN:5:FREQ_MAX)';
subplot(2,2,1);
plot(fc, (qf(fc)-fc)./fc*100, 'Color', cAz);
xlabel('Frequência comandada (Hz)'); ylabel('Erro (%)'); title('Quantização do Timer1 (prescaler 8)');
subplot(2,2,2);
plot(fc, qf(fc)-fc, 'Color', cVm); hold on;
xlabel('Frequência comandada (Hz)'); ylabel('Erro absoluto (Hz)'); title(sprintf('Resolução em 14 kHz: ~%.0f Hz', (14000^2)/(FCPU/8)));
% (b) rampa e degrau de comando (teste 't' do firmware)
dtm = 0.001;  tm = (0:dtm:2)';  nm = numel(tm);
cmd = {min(accMax*tm,3000), 3000*(tm>=0.2)};  nome = {'Rampa a accMax até 3000 Hz (teste t)','Degrau de 3000 Hz'};
for c = 1:2
    phd = 0;  vel = zeros(nm,1);
    for k = 1:nm
        fk = cmd{c}(k);
        if fk < FREQ_MIN
            tau = 0;
        else
            tau = min(max(Kmot*(Kpfm*qf(fk) - phd), -tauMax), tauMax);
        end
        phd = phd + dtm*(tau - bw*phd)/Jw;
        vel(k) = phd;
    end
    subplot(2,2,2+c);
    plot(tm, cmd{c}*Kpfm*60/(2*pi), '--', 'Color', cCz); hold on;
    plot(tm, vel*60/(2*pi), 'Color', cAz);
    xlabel('Tempo (s)'); ylabel('Velocidade da roda (rpm)'); title(nome{c});
    legend('Referência (PFM × Kpfm)','Velocidade real (modelo)','Location','southeast');
end
if salvarFiguras, print(fig,fullfile(pastaFig,'fig13_acionamento'),'-dpng','-r300'); end

%% ===================== 5. SIMULACAO EM MALHA FECHADA =================
% ---- 5.1 Lista de corridas ----
base = struct('nome','Referência (Kp=7000, Kd=200, Kw=1)','Kp',Kp0,'Ki',Ki0,'Kd',Kd0,'Kw',Kw0,'R',R0, ...
              'th0',0,'hold',1.5,'forcado',false,'tDist',5,'dist',0.015,'T',10);
runs = base;                                           % 1: referencia
runs(2)=base; runs(2).nome='Kd = 400';  runs(2).Kd=400;
runs(3)=base; runs(3).nome='Kd = 100';  runs(3).Kd=100;
runs(4)=base; runs(4).nome='Kd = 0';    runs(4).Kd=0;
runs(5)=base; runs(5).nome='Kw = 0';    runs(5).Kw=0;
runs(6)=base; runs(6).nome='Kw = 3';    runs(6).Kw=3;
runs(7)=base; runs(7).nome='Ki = 300';  runs(7).Ki=300;
idxGanhos = 1:7;

angIni = [0.5 1 1.5 2 2.5 3 4];                         % partida ja ARMADA com roda parada
for k = 1:numel(angIni)
    runs(end+1) = base;  r = numel(runs);
    runs(r).nome = sprintf('theta0 = %.1f°', angIni(k));
    runs(r).th0 = angIni(k); runs(r).forcado = true; runs(r).tDist = 99; runs(r).dist = 0; runs(r).T = 4;
end
idxBacia = 7 + (1:numel(angIni));

distAmp = [0.005 0.010 0.015 0.020 0.025 0.030 0.040];  % pulso de 30 ms, N m
for k = 1:numel(distAmp)
    runs(end+1) = base;  r = numel(runs);
    runs(r).nome = sprintf('dist = %.3f N m', distAmp(k));
    runs(r).dist = distAmp(k);
end
idxDist = 7 + numel(angIni) + (1:numel(distAmp));

% ---- 5.2 Laco principal ----
res = struct('t',{},'th',{},'ang',{},'acc',{},'gyr',{},'rate',{},'rateF',{},'wheel',{},'fg',{},'modo',{},'tau',{},'caiu',{});
fprintf('\nSimulando %d corridas ...\n', numel(runs));
for ir = 1:numel(runs)
    P = runs(ir);
    rng(1);                                            % mesmo ruido em todas as corridas
    n = round(P.T/dtc);
    X = [P.th0*pi/180; 0; 0];                          % [theta; theta_dot; phi_dot]
    wheel = 0; integ = 0; thdd = 0;
    if P.forcado, modo = 3; else, modo = 0; end        % 0 PARADA 1 ACELERANDO 2 PRONTA 3 ARMADA 4 DESACELERANDO
    ang = P.th0; bKal = 0; Pk = eye(2); rateF = 0; gyrInt = P.th0;
    nearSince = NaN; modeSince = 0; zeroSince = NaN; lieSince = NaN; brakeSince = -10;
    rampa = @(w,alvo) w + max(min(alvo - w, SPIN_RATE*dtc), -SPIN_RATE*dtc);
    L = nan(n,12);  caiu = false;  nValid = n;

    for k = 1:n
        tk   = (k-1)*dtc;
        held = (~P.forcado) && (tk < P.hold);          % haste presa na mao ate 'hold'
        th = X(1);  thd = X(2);

        % ---- sensores (MPU6050): acelerometro com termos dinamicos + quantizacao ----
        along = (g*cos(th) - rs*thd^2 + sigAcc*randn)/g;
        perp  = (g*sin(th) - rs*thdd  + sigAcc*randn)/g;
        along = round(along*ACC_LSB)/ACC_LSB;  perp = round(perp*ACC_LSB)/ACC_LSB;
        accAng = atan2(perp, along)*180/pi;
        rate = round((thd*180/pi + gyroBiasR + sigGyro*randn)*GYRO_LSB)/GYRO_LSB;
        gyrInt = gyrInt + rate*dtc;

        % ---- filtro de Kalman 1D (identico ao firmware) ----
        r_ = rate - bKal;  ang = ang + dtc*r_;
        Pk(1,1) = Pk(1,1) + dtc*(dtc*Pk(2,2) - Pk(1,2) - Pk(2,1) + Qang);
        Pk(1,2) = Pk(1,2) - dtc*Pk(2,2);
        Pk(2,1) = Pk(2,1) - dtc*Pk(2,2);
        Pk(2,2) = Pk(2,2) + Qbias*dtc;
        S = Pk(1,1) + P.R;  K0 = Pk(1,1)/S;  Kb = Pk(2,1)/S;
        yk = accAng - ang;  ang = ang + K0*yk;  bKal = bKal + Kb*yk;
        P00 = Pk(1,1); P01 = Pk(1,2);
        Pk(1,1) = Pk(1,1) - K0*P00;  Pk(1,2) = Pk(1,2) - K0*P01;
        Pk(2,1) = Pk(2,1) - Kb*P00;  Pk(2,2) = Pk(2,2) - Kb*P01;
        rateF = 0.4*r_ + 0.6*rateF;
        err = ang - trimDeg;

        % ---- maquina de estados (identica ao firmware) ----
        if abs(err) > LIE_DEG
            if isnan(lieSince), lieSince = tk; end
        else
            lieSince = NaN;
        end
        lying = ~isnan(lieSince) && (tk - lieSince > 2);
        switch modo
            case 0   % PARADA
                if abs(err) < SPIN_DEG && (tk - brakeSince) >= BRAKE_MIN
                    if isnan(nearSince), nearSince = tk; end
                    if tk - nearSince > 0.5, wheel = 0; modo = 1; modeSince = tk; end
                else
                    nearSince = NaN;
                end
            case 1   % ACELERANDO
                wheel = rampa(wheel, wheelBias);
                if lying, modo = 4; zeroSince = NaN;
                elseif wheel >= wheelBias, modo = 2; modeSince = tk; end
            case 2   % PRONTA
                wheel = rampa(wheel, wheelBias);
                if lying, modo = 4; zeroSince = NaN;
                elseif abs(err) < ARM_DEG && abs(rateF) < ARM_RATE && abs(wheel - wheelBias) < 200 && (tk - modeSince) > 0.3
                    integ = 0; modo = 3; modeSince = tk;
                end
            case 3   % ARMADA: lei de controle
                if abs(err) > FALL_DEG
                    if wheelBias > 0, modo = 4; zeroSince = NaN; else, modo = 2; modeSince = tk; end
                else
                    acc = -(P.Kp*err + P.Ki*integ + P.Kd*rateF - P.Kw*(wheel - wheelBias));   % [Hz/s]
                    if abs(acc) > accMax
                        acc = min(max(acc,-accMax),accMax);              % saturou: sem anti-windup acumulando
                    else
                        integ = min(max(integ + err*dtc, -I_MAX), I_MAX);
                    end
                    wheel = wheel + acc*dtc;
                    if wheelBias > 0, wheel = min(max(wheel, FREQ_MIN+100), FREQ_MAX);
                    else,             wheel = min(max(wheel, -FREQ_MAX), FREQ_MAX); end
                end
            case 4   % DESACELERANDO
                wheel = rampa(wheel, 0);
                if wheel <= 0
                    if isnan(zeroSince), zeroSince = tk; end
                    if tk - zeroSince > 1.5, wheel = 0; modo = 0; brakeSince = tk; nearSince = NaN; end
                end
        end

        % ---- acionamento: PFM -> velocidade de referencia da roda ----
        if abs(wheel) < FREQ_MIN
            livre = true;  phref = 0;                                   % PFM desligado: roda livre
        else
            livre = false;
            phref = -sign(wheel)*Kpfm*qf(min(abs(wheel),FREQ_MAX));     % quantizacao do Timer1
        end
        brake = (modo == 0);                                            % freio ligado na PARADA

        % ---- integra a planta (RK4, 4 passos de 1 ms) ----
        dist = P.dist*(tk >= P.tDist && tk < P.tDist + 0.03);
        for s = 1:nsub
            if brake
                tau = min(max(Kmot*(0 - X(3)), -tauMax), tauMax);
            elseif livre
                tau = 0;
            else
                tau = min(max(Kmot*(phref - X(3)), -tauMax), tauMax);
            end
            k1 = planta(X,           tau, dist, held);
            k2 = planta(X + h/2*k1,  tau, dist, held);
            k3 = planta(X + h/2*k2,  tau, dist, held);
            k4 = planta(X + h*k3,    tau, dist, held);
            X  = X + h/6*(k1 + 2*k2 + 2*k3 + k4);
        end
        thdd = k1(2);

        % ---- registro ----
        L(k,:) = [tk, X(1)*180/pi, ang, accAng, gyrInt, rate - bKal, rateF, wheel, -X(3)/Kpfm, modo, tau, X(2)*180/pi];
        if abs(X(1))*180/pi > 45, caiu = true; nValid = k; break; end
    end
    L = L(1:nValid,:);
    res(ir).t = L(:,1);   res(ir).th = L(:,2);  res(ir).ang = L(:,3);  res(ir).acc = L(:,4);
    res(ir).gyr = L(:,5); res(ir).rate = L(:,6); res(ir).rateF = L(:,7); res(ir).wheel = L(:,8);
    res(ir).fg = L(:,9);  res(ir).modo = L(:,10); res(ir).tau = L(:,11); res(ir).caiu = caiu;
end
fprintf('Simulacao concluida em %.1f s.\n', toc);

%% ===================== 6. TABELA DE INDICADORES ======================
fprintf('\n================ INDICADORES (corrida 1 = referência) ================\n');
fprintf('%-34s %-11s %9s %14s %11s %12s\n','Caso','Situacao','t_fim(s)','RMS 2-4.9s(deg)','max(deg)','max Vel(Hz)');
for ir = [idxGanhos idxBacia idxDist]
    P = runs(ir);  R_ = res(ir);
    jr = R_.t > P.hold + 0.5 & R_.t < P.tDist - 0.1;
    if P.forcado, jr = R_.t > 0.5; end
    if P.forcado, pos = R_.t >= 0; else, pos = R_.t > P.hold; end
    if any(jr), rmsv = sqrt(mean(R_.th(jr).^2)); else, rmsv = NaN; end
    if R_.caiu, st = 'CAIU'; else, st = 'equilibrou'; end
    fprintf('%-34s %-11s %9.2f %14.3f %11.2f %12.0f\n', P.nome, st, R_.t(end), rmsv, max(abs(R_.th(pos))), max(abs(R_.wheel)));
end

%% ===================== 7. FIGURAS DA CORRIDA DE REFERENCIA ===========
R1 = res(1);  P1 = runs(1);
arm = R1.modo == 3;
ia = find(diff([0; arm; 0]));                         % limites dos trechos ARMADA
ts = P1.tDist;

% ---- Figura 12: estimacao angular ----
fig = figure('Name','Fig12 Estimacao','Color','w','Position',[160 160 960 520]);
subplot(2,1,1); hold on;
plot(R1.t, R1.acc, 'Color', [cAm 0.6], 'LineWidth', 0.8);
plot(R1.t, R1.gyr, 'Color', cVd);
plot(R1.t, R1.ang, 'Color', cAz);
plot(R1.t, R1.th,  'k--');
ylabel('Ângulo (°)'); ylim([-4 4]); xlim([0 R1.t(end)]);
legend('Só acelerômetro','Só giroscópio (integrado)','Kalman','Real (simulado)','Location','northwest','Orientation','horizontal');
title('Estimação angular');
subplot(2,1,2); hold on;
plot(R1.t, R1.acc - R1.th, 'Color', [cAm 0.6], 'LineWidth', 0.8);
plot(R1.t, R1.gyr - R1.th, 'Color', cVd);
plot(R1.t, R1.ang - R1.th, 'Color', cAz);
ylabel('Erro de estimação (°)'); xlabel('Tempo (s)'); ylim([-2 2]); xlim([0 R1.t(end)]);
legend(sprintf('Acel. (rms %.2f°)',sqrt(mean((R1.acc-R1.th).^2))), ...
       sprintf('Giro (rms %.2f°)',sqrt(mean((R1.gyr-R1.th).^2))), ...
       sprintf('Kalman (rms %.2f°)',sqrt(mean((R1.ang-R1.th).^2))),'Location','northwest','Orientation','horizontal');
if salvarFiguras, print(fig,fullfile(pastaFig,'fig12_estimacao'),'-dpng','-r300'); end

% ---- Figura 14: resposta angular ----
fig = figure('Name','Fig14 Resposta angular','Color','w','Position',[180 180 960 420]); hold on;
hp = [];
for q = 1:2:numel(ia)-1
    p_ = patch([R1.t(ia(q)) R1.t(ia(q+1)-1) R1.t(ia(q+1)-1) R1.t(ia(q))],[-5 -5 5 5],cAz,'FaceAlpha',0.08,'EdgeColor','none');
    if isempty(hp), hp = p_; else, set(p_,'HandleVisibility','off'); end
end
h1 = plot(R1.t, R1.th, 'Color', cAz);
h2 = plot(R1.t, R1.ang, 'Color', cVm, 'LineWidth', 0.8);
xline(P1.hold,'--','Soltura','Color',cCz,'LabelVerticalAlignment','bottom');
xline(ts,'--',sprintf('Perturbação %.0f mN m / 30 ms',P1.dist*1e3),'Color',cCz,'LabelVerticalAlignment','bottom');
xlabel('Tempo (s)'); ylabel('Ângulo da haste (°)'); ylim([-3 3]); xlim([0 R1.t(end)]);
if isempty(hp), legend([h1 h2],{'Ângulo real','Ângulo estimado (Kalman)'},'Location','northeast');
else, legend([hp h1 h2],{'Controle armado','Ângulo real','Ângulo estimado (Kalman)'},'Location','northeast'); end
title('Resposta angular da haste (simulação)');
if salvarFiguras, print(fig,fullfile(pastaFig,'fig14_resposta_angular'),'-dpng','-r300'); end

% ---- Figura 15: telemetria (mesmos nomes do Serial Plotter) ----
fig = figure('Name','Fig15 Telemetria','Color','w','Position',[200 100 960 760]);
tp = (0:0.06:R1.t(end))';                              % amostragem de 60 ms, como o firmware
ip = interp1(R1.t, (1:numel(R1.t))', tp, 'nearest','extrap');
subplot(4,1,1); plot(tp, R1.ang(ip), 'Color', cAz); ylabel('Ang (°)'); title('Telemetria simulada (60 ms)'); ylim([-3 3]);
subplot(4,1,2); plot(tp, R1.rateF(ip), 'Color', cVm); ylabel('Giro (°/s)');
subplot(4,1,3); plot(tp, R1.wheel(ip), 'Color', cAz); hold on; plot(tp, R1.fg(ip), '--', 'Color', cVd);
ylabel('Hz de PFM'); legend('Vel (comandada)','FG (real)','Location','northeast');
subplot(4,1,4); stairs(tp, double(R1.modo(ip)==3), 'Color', cRx); ylabel('Arm'); ylim([-0.1 1.1]); xlabel('Tempo (s)');
for q = 1:4, subplot(4,1,q); xlim([0 R1.t(end)]); end
if salvarFiguras, print(fig,fullfile(pastaFig,'fig15_telemetria'),'-dpng','-r300'); end

% ---- Esforco de controle ----
fig = figure('Name','Esforco de controle','Color','w','Position',[220 120 960 480]);
subplot(2,1,1); plot(R1.t, R1.tau*1e3, 'Color', cAz); hold on; yline(tauMax*1e3,'--','Color',cCz); yline(-tauMax*1e3,'--','Color',cCz);
ylabel('Torque do motor (mN m)'); title('Esforço do atuador (referência)'); xlim([0 R1.t(end)]);
subplot(2,1,2); plot(R1.t, R1.wheel*Kpfm*60/(2*pi), 'Color', cVm);
ylabel('Velocidade da roda (rpm)'); xlabel('Tempo (s)'); xlim([0 R1.t(end)]);
if salvarFiguras, print(fig,fullfile(pastaFig,'fig_esforco'),'-dpng','-r300'); end

%% ===================== 8. SENSIBILIDADE AOS GANHOS ===================
fig = figure('Name','Ganhos','Color','w','Position',[240 140 960 560]);
cores = [cAz; cVd; cAm; cVm; cRx; cCz; 0 0 0];
for q = 1:numel(idxGanhos)
    subplot(2,1,1); hold on;
    plot(res(idxGanhos(q)).t, res(idxGanhos(q)).th, 'Color', cores(q,:));
end
subplot(2,1,1); ylim([-6 6]); xlim([0 10]); ylabel('Ângulo real (°)'); xlabel('Tempo (s)');
title('Sensibilidade aos ganhos (ângulos fora de ±6° = queda)');
legend({runs(idxGanhos).nome},'Location','northwest','NumColumns',2);
subplot(2,1,2);
rmsG = zeros(1,numel(idxGanhos)); okG = false(1,numel(idxGanhos));
for q = 1:numel(idxGanhos)
    Rq = res(idxGanhos(q)); jr = Rq.t > 2 & Rq.t < 4.9;
    if any(jr), rmsG(q) = sqrt(mean(Rq.th(jr).^2)); end
    okG(q) = ~Rq.caiu;
end
bb = bar(rmsG); bb.FaceColor = 'flat';
cm = repmat(cVm,numel(idxGanhos),1); cm(okG,:) = repmat(cAz,nnz(okG),1); bb.CData = cm;
set(gca,'XTickLabel',{runs(idxGanhos).nome}); ylabel('RMS do ângulo, 2-4,9 s (°)');
title('Azul = equilibrou   |   Laranja = caiu');
if salvarFiguras, print(fig,fullfile(pastaFig,'fig_ganhos'),'-dpng','-r300'); end

%% ===================== 9. REGIAO DE RECUPERACAO ======================
fig = figure('Name','Recuperacao','Color','w','Position',[260 160 960 420]);
subplot(1,2,1);
mxB = zeros(1,numel(idxBacia)); okB = false(1,numel(idxBacia));
for q = 1:numel(idxBacia), Rq = res(idxBacia(q)); mxB(q) = max(abs(Rq.th)); okB(q) = ~Rq.caiu; end
bb = bar(angIni, min(mxB,15)); bb.FaceColor = 'flat';
cm = repmat(cVm,numel(idxBacia),1); cm(okB,:) = repmat(cAz,nnz(okB),1); bb.CData = cm;
xlabel('Ângulo inicial (°), controle armado, roda parada'); ylabel('Máx |\theta| (°)  [truncado em 15°]');
title('Região de recuperação (azul = equilibrou)');
subplot(1,2,2);
mxD = zeros(1,numel(idxDist)); okD = false(1,numel(idxDist));
for q = 1:numel(idxDist), Rq = res(idxDist(q)); jp = Rq.t > ts; mxD(q) = max(abs(Rq.th(jp))); okD(q) = ~Rq.caiu; end
bb = bar(distAmp*1e3, min(mxD,15)); bb.FaceColor = 'flat';
cm = repmat(cVm,numel(idxDist),1); cm(okD,:) = repmat(cAz,nnz(okD),1); bb.CData = cm;
xlabel('Pulso de torque de 30 ms (mN m)'); ylabel('Máx |\theta| após perturbação (°)  [truncado em 15°]');
title('Perturbação máxima admissível');
if salvarFiguras, print(fig,fullfile(pastaFig,'fig_recuperacao'),'-dpng','-r300'); end

%% ===================== 10. SALVAR DADOS ==============================
save('resultados_simulacao.mat','res','runs','A','B','C','D','polos');
fprintf('\nFiguras em ./%s  |  dados em resultados_simulacao.mat\n', pastaFig);
fprintf(['LEMBRETE: Jp, bth, bw, Kpfm, tauM, tauMax e rs são ASSUMIDOS (seção 1).\n' ...
         'Troque pelos valores medidos antes de citar números no artigo.\n']);