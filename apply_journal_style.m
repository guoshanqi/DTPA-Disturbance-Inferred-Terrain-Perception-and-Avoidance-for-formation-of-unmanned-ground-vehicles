function apply_journal_style(ax, font_size)
    if nargin < 2
        font_size = 10;
    else
        ax.LabelFontSizeMultiplier = 1;
        ax.TitleFontSizeMultiplier = 1;
    end
    ax.FontName = 'Times New Roman';
    ax.FontSize = font_size;
    ax.LineWidth = 0.8;
    ax.Box = 'on';
    ax.TickDir = 'in';
    ax.XMinorTick = 'on';
    ax.YMinorTick = 'on';
    ax.XGrid = 'on';
    ax.YGrid = 'on';
    ax.XMinorGrid = 'on';
    ax.YMinorGrid = 'on';
    ax.GridColor = [0.82, 0.82, 0.82];
    ax.MinorGridColor = [0.90, 0.90, 0.90];
    ax.GridLineStyle = '--';
    ax.MinorGridLineStyle = ':';
    ax.GridAlpha = 0.65;
    ax.MinorGridAlpha = 0.45;
    ax.Layer = 'top';
end
