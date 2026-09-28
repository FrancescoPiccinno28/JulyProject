function plotLearningCurve(hist, titleStr)
% Grafico  dell'evoluzione del reinforncement learning per ogni episodio
%

if nargin < 2, titleStr = 'Curva di apprendimento (RL)'; end

ep = 1:numel(hist.reward);
w = max(1, round(numel(ep)/40));      % finestra media mobile (~2.5% degli episodi)

figure('Name', titleStr, 'Color','w', 'Position',[1040 80 720 760]);

% --- 1) Ricompensa per episodio ---
subplot(4,1,1);
plot(ep, hist.reward, '-', 'Color',[0.8 0.85 0.95]); hold on;
plot(ep, movavg(hist.reward, w), 'b-', 'LineWidth', 1.8); grid on;
ylabel('ricompensa'); title('Ricompensa per episodio (grezza + media mobile)');
legend('grezza','media mobile','Location','southeast');

% --- 2) Passi per episodio ---
subplot(4,1,2);
plot(ep, hist.steps, '-', 'Color',[0.95 0.85 0.8]); hold on;
plot(ep, movavg(hist.steps, w), '-', 'Color',[0.85 0.33 0.10], 'LineWidth',1.8);
grid on; ylabel('passi'); title('Passi per episodio (media mobile)');

% --- 3) Tasso di successo ---
subplot(4,1,3);
plot(ep, movavg(hist.success, w), '-', 'Color',[0.10 0.60 0.20], 'LineWidth',1.8);
grid on; ylim([-0.05 1.05]); ylabel('successo');
title('Tasso di successo (media mobile)');

% --- 4) Epsilon (esplorazione) ---
subplot(4,1,4);
plot(ep, hist.eps, 'k-', 'LineWidth',1.5); grid on;
ylabel('\epsilon'); xlabel('episodio');
title('Esplorazione \epsilon (decrescente)');

end

% ======================================================================
function y = movavg(x, w)
% Media mobile 
if w <= 1, y = x; return; end
k = ones(1,w)/w;
y = conv(x, k, 'same');
% correggi i bordi (dove la finestra e' parziale)
n = numel(x);
for i = 1:min(w,n)
    y(i) = mean(x(1:i));
    y(n-i+1) = mean(x(n-i+1:n));
end
end
