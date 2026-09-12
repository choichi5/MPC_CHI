function ax = acc_axes(ttl, ylab, xlab)
%ACC_AXES  tiledlayout 안에 '제목/축이름/grid/hold' 가 준비된 축을 하나 만든다.
%   그림 스크립트마다 반복되던 4줄(nexttile; hold on; grid on; title …)을 한 줄로.
%
%   ax = ACC_AXES('제목','y축')          x축 이름 없이
%   ax = ACC_AXES('제목','y축','x축')    x축 이름까지
ax = nexttile;
hold(ax,'on');
grid(ax,'on');
title(ax, ttl);
ylabel(ax, ylab);
if nargin > 2 && ~isempty(xlab)
    xlabel(ax, xlab);
end
end
