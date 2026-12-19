function save_fig(fig, folder, name)
%SAVE_FIG  Export a figure as 300-dpi PNG (report/slides) and vector PDF.
if ~exist(folder, 'dir'), mkdir(folder); end
png = fullfile(folder, [name '.png']);
pdf = fullfile(folder, [name '.pdf']);
if exist('exportgraphics', 'file') || exist('exportgraphics', 'builtin')
    exportgraphics(fig, png, 'Resolution', 300);
    exportgraphics(fig, pdf, 'ContentType', 'vector');
else                                   % Octave / old MATLAB
    set(fig, 'PaperPositionMode', 'auto');
    print(fig, png, '-dpng', '-r300');
    print(fig, pdf, '-dpdf', '-bestfit');
end
close(fig);
end
