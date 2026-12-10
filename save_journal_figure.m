function save_journal_figure(fig, output_dir, file_stem)
    exportgraphics(fig, fullfile(output_dir, [file_stem, '.png']), ...
        'Resolution', 600);
end
