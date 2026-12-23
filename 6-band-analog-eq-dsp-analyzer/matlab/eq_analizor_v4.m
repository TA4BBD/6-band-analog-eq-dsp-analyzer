function eq_analizor_v4(comPort)
% 6-Bant Analog vs Dijital EQ & Canli FFT Analizoru (v4 - Birlesik & MP3 Destekli)
% - 4 Giris Kaynagi: ESP32 (COM), Canli Ses Girisi (Jak/Mik/Sistem), Hz Ureteci, MP3/WAV Dosya
% - Bagimsiz Cikis Cihazi Secimi (Hoparlor / Kulaklik)
% - Yuksek Q (1.05 .. 15.0) Keskin 6-Bant IIR Dijital Ekolayzir + Tam Kesim (FFT Sifirlama)
% - Serbest sureli Kaydi Baslat / Durdur ve 3 kanalli Kayit Inceleyici

    DEFAULT_PORT = 'COM11';
    BAUD_RATE    = 921600;
    CHUNK        = 512;           % ESP32 CHUNK_SAMPLES
    PKT_BYTES    = 2 + CHUNK * 4; % 2 byte baslik (0xFFFF) + 512*2 uint16
    VREF_NOMINAL = 1.57;
    MAX_REC_SEC  = 180;
    OUT_FS       = 44100;

    if nargin < 1 || isempty(comPort)
        comPort = DEFAULT_PORT;
    elseif isnumeric(comPort)
        comPort = sprintf('COM%d', comPort);
    else
        comPort = upper(strtrim(char(comPort)));
    end

    % --- Durum Degiskenleri ---
    Fs           = 10000;
    measuredFs   = 10000;
    isStreaming  = false;
    isRecording  = false;
    sp           = [];
    recObj       = [];
    rawByteBuf   = uint8([]);

    % MP3/WAV Dosya Oynatma degiskenleri
    fileData     = [];
    fileFs       = 44100;
    fileIdx      = 1;
    fileNameStr  = '';

    % Canli grafik tamponlari
    WIN_N        = 1024;
    bufRaw       = ones(WIN_N, 1) * VREF_NOMINAL;
    bufEq        = ones(WIN_N, 1) * VREF_NOMINAL;
    bufDig       = ones(WIN_N, 1) * VREF_NOMINAL;

    % Eksen histerezis limitleri
    acYMax       = 0.50;
    fftYMax      = 0.30;
    barYMax      = 0.25;

    % Kayit tamponlari
    recRawCells  = {};
    recEqCells   = {};
    recDigCells  = {};
    recSamples   = 0;

    % Dijital Hz Ureteci degiskenleri
    genFreq       = 1000;
    genPhase      = 0;
    genSampCount  = 0;

    % Dijital EQ parametreleri ve IIR filtre durumlari
    bandShort    = {'159', '323', '690', '1.5k', '3.3k', '4.2k*'};
    bandNames    = {'P1 (159)', 'P2 (323)', 'P3 (690)', ...
                    'P4 (1.5k)', 'P5 (3.3k)', 'P6 (4.2k*)'};
    centerFreqs  = [159.2, 322.9, 689.8, 1517.5, 3283.1];
    digGains     = ones(1, 6);
    qOptions     = [1.05, 2.20, 4.00, 6.00, 10.00, 15.00];
    digQ         = 1.05;
    bDig         = cell(1, 6);
    aDig         = cell(1, 6);
    zDig         = cell(1, 6);
    hpDigState   = -VREF_NOMINAL;
    rebuildDigitalFilters();

    % Canli ses motoru
    hasADW          = (exist('audioDeviceWriter', 'file') == 2);
    audioEngineType = 'NONE';
    audioStatusStr  = 'KAPALI';
    adw             = [];
    ppPlayers       = cell(1, 4);
    ppIdx           = 1;
    ppBuf           = [];
    hpAudState      = -VREF_NOMINAL;
    prevAudSamp     = 0;
    gainOptions     = [1, 2, 3, 5, 8];
    testPlayer      = [];

    % Cihaz listeleri
    [portList, defPortIdx] = buildPortList(comPort);
    [inDevNames, inDevIDs, outDevNames, outDevIDs] = scanAudioDevices();

    % =====================================================================
    % ANA ARAYUZ (GUI)
    % =====================================================================
    fig = figure('Name', '6-Bant Analog vs Dijital EQ & Canli FFT Analizoru v4 (MP3 Destekli)', ...
        'NumberTitle', 'off', 'Color', [0.10 0.11 0.14], ...
        'Position', [50 40 1380 810], 'CloseRequestFcn', @onClose);

    % --- UST KONTROL CUBUGU - SATIR 1 ---
    uicontrol(fig, 'Style', 'text', 'String', 'Kaynak:', ...
        'Units', 'normalized', 'Position', [0.008 0.953 0.042 0.028], ...
        'BackgroundColor', [0.10 0.11 0.14], 'ForegroundColor', [0.4 0.9 1.0], ...
        'FontWeight', 'bold', 'HorizontalAlignment', 'left');

    popSource = uicontrol(fig, 'Style', 'popupmenu', ...
        'String', {'ESP32 (COM)', 'Jak / Mik / Sistem', 'Hz Ureteci', 'Ses Dosyasi (MP3/WAV)'}, ...
        'Value', 1, 'Units', 'normalized', 'Position', [0.050 0.955 0.112 0.030], ...
        'BackgroundColor', [0.18 0.20 0.24], 'ForegroundColor', 'w', ...
        'FontWeight', 'bold', 'Callback', @onSourceChange);

    % Dinamik kaynak secicileri (moda gore gorunur)
    popPort = uicontrol(fig, 'Style', 'popupmenu', ...
        'String', portList, 'Value', defPortIdx, ...
        'Units', 'normalized', 'Position', [0.166 0.955 0.145 0.030], ...
        'BackgroundColor', [0.18 0.20 0.24], 'ForegroundColor', 'w', 'FontWeight', 'bold');

    popInDev = uicontrol(fig, 'Style', 'popupmenu', ...
        'String', inDevNames, 'Value', 1, 'Visible', 'off', ...
        'Units', 'normalized', 'Position', [0.166 0.955 0.145 0.030], ...
        'BackgroundColor', [0.18 0.20 0.24], 'ForegroundColor', [0.95 0.85 0.45]);

    popWave = uicontrol(fig, 'Style', 'popupmenu', ...
        'String', {'Sinus', 'Kare', 'Testere', 'Beyaz Gurultu', '6-Bant Test'}, ...
        'Value', 1, 'Visible', 'off', ...
        'Units', 'normalized', 'Position', [0.166 0.955 0.088 0.030], ...
        'BackgroundColor', [0.18 0.20 0.24], 'ForegroundColor', [0.4 0.95 0.6]);

    edtGenHz = uicontrol(fig, 'Style', 'edit', 'String', num2str(genFreq), 'Visible', 'off', ...
        'Units', 'normalized', 'Position', [0.258 0.954 0.053 0.032], ...
        'BackgroundColor', [0.18 0.20 0.24], 'ForegroundColor', [0.4 0.95 0.6], ...
        'FontWeight', 'bold', 'TooltipString', 'Uretilecek Frekans (Hz)', ...
        'Callback', @onGenHzChange);

    btnLoadFile = uicontrol(fig, 'Style', 'pushbutton', 'String', 'Dosya Sec (.mp3/.wav)', ...
        'Visible', 'off', 'Units', 'normalized', 'Position', [0.166 0.953 0.145 0.033], ...
        'BackgroundColor', [0.22 0.48 0.68], 'ForegroundColor', 'w', ...
        'FontWeight', 'bold', 'Callback', @onLoadFile);

    btnRefresh = uicontrol(fig, 'Style', 'pushbutton', 'String', 'Yenile', ...
        'Units', 'normalized', 'Position', [0.315 0.953 0.044 0.033], ...
        'BackgroundColor', [0.28 0.30 0.36], 'ForegroundColor', 'w', ...
        'Callback', @onRefreshAll);

    btnStream = uicontrol(fig, 'Style', 'pushbutton', 'String', 'Baglan & Baslat', ...
        'Units', 'normalized', 'Position', [0.364 0.952 0.095 0.035], ...
        'BackgroundColor', [0.16 0.62 0.34], 'ForegroundColor', 'w', ...
        'FontWeight', 'bold', 'Callback', @onToggleStream);

    btnRecord = uicontrol(fig, 'Style', 'pushbutton', 'String', 'Kaydi Baslat', ...
        'Units', 'normalized', 'Position', [0.464 0.952 0.115 0.035], ...
        'BackgroundColor', [0.22 0.45 0.78], 'ForegroundColor', 'w', ...
        'FontWeight', 'bold', 'Enable', 'off', 'Callback', @onToggleRecord);

    popView = uicontrol(fig, 'Style', 'popupmenu', ...
        'String', {'DC (0-3.3V)', 'AC (Sifir)'}, ...
        'Units', 'normalized', 'Position', [0.585 0.955 0.075 0.030], ...
        'BackgroundColor', [0.18 0.20 0.24], 'ForegroundColor', 'w');

    uicontrol(fig, 'Style', 'text', 'String', 'Fs:', ...
        'Units', 'normalized', 'Position', [0.665 0.953 0.022 0.028], ...
        'BackgroundColor', [0.10 0.11 0.14], 'ForegroundColor', 'w', 'HorizontalAlignment', 'right');

    edtFs = uicontrol(fig, 'Style', 'edit', 'String', num2str(Fs), ...
        'Units', 'normalized', 'Position', [0.690 0.954 0.052 0.032], ...
        'BackgroundColor', [0.18 0.20 0.24], 'ForegroundColor', [0.4 0.95 0.6], ...
        'FontWeight', 'bold', 'Callback', @onManualFs);

    btnApplyFs = uicontrol(fig, 'Style', 'pushbutton', 'String', 'Olculen Fs Uygula', ...
        'Units', 'normalized', 'Position', [0.747 0.952 0.105 0.035], ...
        'BackgroundColor', [0.55 0.42 0.15], 'ForegroundColor', 'w', ...
        'FontWeight', 'bold', 'Callback', @onApplyMeasuredFs);

    chkShowDig = uicontrol(fig, 'Style', 'checkbox', 'String', 'Dijital EQ Goster', 'Value', 1, ...
        'Units', 'normalized', 'Position', [0.862 0.954 0.125 0.030], ...
        'BackgroundColor', [0.10 0.11 0.14], 'ForegroundColor', [0.25 0.95 0.45], ...
        'FontWeight', 'bold', 'Callback', @onToggleDigVis);

    % --- UST KONTROL CUBUGU - SATIR 2 ---
    uicontrol(fig, 'Style', 'text', 'String', 'Ses:', ...
        'Units', 'normalized', 'Position', [0.008 0.912 0.030 0.028], ...
        'BackgroundColor', [0.10 0.11 0.14], 'ForegroundColor', 'w', 'HorizontalAlignment', 'left');

    popAudio = uicontrol(fig, 'Style', 'popupmenu', ...
        'String', {'Sessiz (Grafik)', 'Analog EQ (GPIO 2)', 'Dijital EQ (Yazilim)', 'Ham (Giris)'}, ...
        'Units', 'normalized', 'Position', [0.040 0.914 0.122 0.030], ...
        'BackgroundColor', [0.18 0.20 0.24], 'ForegroundColor', 'w', ...
        'Callback', @onAudioModeChange);

    uicontrol(fig, 'Style', 'text', 'String', 'Cikis Cihazi:', ...
        'Units', 'normalized', 'Position', [0.168 0.912 0.068 0.028], ...
        'BackgroundColor', [0.10 0.11 0.14], 'ForegroundColor', [1.0 0.85 0.35], ...
        'FontWeight', 'bold', 'HorizontalAlignment', 'right');

    popOutDev = uicontrol(fig, 'Style', 'popupmenu', ...
        'String', outDevNames, 'Value', 1, ...
        'Units', 'normalized', 'Position', [0.240 0.914 0.218 0.030], ...
        'BackgroundColor', [0.18 0.20 0.24], 'ForegroundColor', 'w', ...
        'Callback', @onAudioModeChange);

    uicontrol(fig, 'Style', 'text', 'String', 'Kazanc:', ...
        'Units', 'normalized', 'Position', [0.464 0.912 0.044 0.028], ...
        'BackgroundColor', [0.10 0.11 0.14], 'ForegroundColor', 'w', 'HorizontalAlignment', 'right');

    popGain = uicontrol(fig, 'Style', 'popupmenu', ...
        'String', {'1x', '2x', '3x', '5x', '8x'}, 'Value', 3, ...
        'Units', 'normalized', 'Position', [0.512 0.914 0.044 0.030], ...
        'BackgroundColor', [0.18 0.20 0.24], 'ForegroundColor', [1.0 0.85 0.35], 'FontWeight', 'bold');

    uicontrol(fig, 'Style', 'pushbutton', 'String', 'Test Sesi', ...
        'Units', 'normalized', 'Position', [0.562 0.912 0.068 0.033], ...
        'BackgroundColor', [0.45 0.32 0.65], 'ForegroundColor', 'w', ...
        'FontWeight', 'bold', 'Callback', @onTestAudio);

    lblFileInfo = uicontrol(fig, 'Style', 'text', 'String', '', ...
        'Units', 'normalized', 'Position', [0.640 0.912 0.345 0.028], ...
        'BackgroundColor', [0.10 0.11 0.14], 'ForegroundColor', [0.5 0.85 1.0], ...
        'FontSize', 9, 'HorizontalAlignment', 'left');

    % --- Grafik 1: Canli Osiloskop ---
    axTime = axes('Parent', fig, 'Position', [0.050 0.650 0.630 0.225], ...
        'Color', [0.06 0.07 0.09], 'XColor', [0.8 0.8 0.8], 'YColor', [0.8 0.8 0.8]);
    hold(axTime, 'on'); grid(axTime, 'on');
    set(axTime, 'GridColor', [0.28 0.31 0.38], 'GridAlpha', 0.45);
    hVrefLn  = plot(axTime, [0 200], [VREF_NOMINAL VREF_NOMINAL], '--', ...
        'Color', [0.45 0.45 0.45], 'HandleVisibility', 'off');
    hRawTime = plot(axTime, zeros(WIN_N, 1), 'Color', [0.22 0.65 1.0], 'LineWidth', 1.0);
    hEqTime  = plot(axTime, zeros(WIN_N, 1), 'Color', [1.0 0.32 0.25], 'LineWidth', 1.2);
    hDigTime = plot(axTime, zeros(WIN_N, 1), 'Color', [0.22 0.92 0.45], 'LineWidth', 1.2);
    title(axTime, 'Canli Zaman Domeni — Ham (Mavi) | Analog EQ (Kirmizi) | Dijital EQ (Yesil)', 'Color', 'w');
    xlabel(axTime, 'Zaman (ms)', 'Color', [0.85 0.85 0.85]);
    ylabel(axTime, 'Voltaj (V)', 'Color', [0.85 0.85 0.85]);
    ylim(axTime, [0 3.35]);
    xlim(axTime, [0 (WIN_N-1)*(1000/Fs)]);
    legend(axTime, {'Ham (Giris)', 'Analog EQ (GPIO 2)', 'Dijital EQ'}, ...
        'TextColor', 'w', 'Color', [0.12 0.14 0.18], 'EdgeColor', [0.3 0.3 0.3], ...
        'Location', 'northeast', 'Orientation', 'horizontal');

    % --- Grafik 2: Canli FFT Spektrumu ---
    axFft = axes('Parent', fig, 'Position', [0.050 0.355 0.630 0.225], ...
        'Color', [0.06 0.07 0.09], 'XColor', [0.8 0.8 0.8], 'YColor', [0.8 0.8 0.8]);
    hold(axFft, 'on'); grid(axFft, 'on');
    set(axFft, 'GridColor', [0.28 0.31 0.38], 'GridAlpha', 0.45);
    for k = 1:numel(centerFreqs)
        plot(axFft, [centerFreqs(k) centerFreqs(k)], [0 5], ':', ...
            'Color', [0.85 0.72 0.25], 'HandleVisibility', 'off');
    end
    hRawFft = plot(axFft, [0 1], [0 0], 'Color', [0.22 0.65 1.0], 'LineWidth', 1.0);
    hEqFft  = plot(axFft, [0 1], [0 0], 'Color', [1.0 0.32 0.25], 'LineWidth', 1.3);
    hDigFft = plot(axFft, [0 1], [0 0], 'Color', [0.22 0.92 0.45], 'LineWidth', 1.3);
    title(axFft, 'Canli FFT Spektrumu (Merkezler: 159 | 323 | 690 | 1517 | 3283 Hz)', 'Color', 'w');
    xlabel(axFft, 'Frekans (Hz)', 'Color', [0.85 0.85 0.85]);
    ylabel(axFft, 'Genlik (V)', 'Color', [0.85 0.85 0.85]);
    xlim(axFft, [0 Fs/2]);
    ylim(axFft, [0 fftYMax]);
    legend(axFft, {'Ham FFT', 'Analog EQ FFT', 'Dijital EQ FFT'}, ...
        'TextColor', 'w', 'Color', [0.12 0.14 0.18], 'EdgeColor', [0.3 0.3 0.3], ...
        'Location', 'northeast', 'Orientation', 'horizontal');

    % --- Grafik 3: 6-Bant RMS Seviye Olcer ---
    axBar = axes('Parent', fig, 'Position', [0.050 0.055 0.630 0.230], ...
        'Color', [0.06 0.07 0.09], 'XColor', [0.8 0.8 0.8], 'YColor', [0.8 0.8 0.8]);
    grid(axBar, 'on');
    set(axBar, 'GridColor', [0.28 0.31 0.38], 'GridAlpha', 0.45);
    hBars = bar(axBar, zeros(6, 3), 'grouped');
    hBars(1).FaceColor = [0.22 0.65 1.0];
    hBars(2).FaceColor = [1.0 0.32 0.25];
    hBars(3).FaceColor = [0.22 0.92 0.45];
    set(axBar, 'XTick', 1:6, 'XTickLabel', bandNames, ...
        'Color', [0.06 0.07 0.09], 'XColor', [0.9 0.9 0.9], 'YColor', [0.9 0.9 0.9]);
    title(axBar, '6-Bant RMS Seviye Olcer — Ham vs Analog EQ vs Dijital EQ', 'Color', 'w');
    ylabel(axBar, 'Bant RMS (V)', 'Color', [0.85 0.85 0.85]);
    ylim(axBar, [0 barYMax]);
    legend(axBar, {'Ham', 'Analog EQ', 'Dijital EQ'}, ...
        'TextColor', 'w', 'Color', [0.12 0.14 0.18], 'EdgeColor', [0.3 0.3 0.3], ...
        'Location', 'northeast', 'Orientation', 'horizontal');

    % =====================================================================
    % SAG UST: DIJITAL EKOLAYZIR KONTROL PANELI (6 SURGU + YUKSEK Q)
    % =====================================================================
    pnlDig = uipanel('Parent', fig, 'Title', ' Dijital Ekolayzir (Ham -> IIR 6-Bant) ', ...
        'Units', 'normalized', 'Position', [0.695 0.485 0.295 0.405], ...
        'BackgroundColor', [0.13 0.15 0.19], 'ForegroundColor', [0.30 0.95 0.55], ...
        'FontWeight', 'bold', 'FontSize', 10);

    uicontrol(pnlDig, 'Style', 'text', 'String', 'Filtre Keskinligi (Q):', ...
        'Units', 'normalized', 'Position', [0.03 0.87 0.38 0.09], ...
        'BackgroundColor', [0.13 0.15 0.19], 'ForegroundColor', 'w', 'HorizontalAlignment', 'left');

    popQ = uicontrol(pnlDig, 'Style', 'popupmenu', ...
        'String', {'Donanim Esit (Q=1.05)', 'Orta Dar (Q=2.2)', 'Keskin (Q=4.0)', ...
                   'Cok Keskin (Q=6.0)', 'Dar Bant (Q=10.0)', 'Ultra Keskin (Q=15.0)'}, ...
        'Value', 1, 'Units', 'normalized', 'Position', [0.42 0.87 0.55 0.10], ...
        'BackgroundColor', [0.20 0.22 0.27], 'ForegroundColor', 'w', ...
        'Callback', @onChangeQ);

    sldDig = gobjects(1, 6);
    lblDigVal = gobjects(1, 6);
    for k = 1:6
        xPos = 0.035 + (k - 1) * 0.158;
        lblDigVal(k) = uicontrol(pnlDig, 'Style', 'text', 'String', '1.00', ...
            'Units', 'normalized', 'Position', [xPos 0.76 0.14 0.08], ...
            'BackgroundColor', [0.13 0.15 0.19], 'ForegroundColor', [0.35 0.95 0.55], ...
            'FontName', 'Consolas', 'FontSize', 8.5, 'FontWeight', 'bold');

        sldDig(k) = uicontrol(pnlDig, 'Style', 'slider', ...
            'Min', 0, 'Max', 2.0, 'Value', 1.0, 'SliderStep', [0.05 0.20], ...
            'Units', 'normalized', 'Position', [xPos+0.035 0.25 0.070 0.50], ...
            'BackgroundColor', [0.22 0.25 0.30], ...
            'Callback', @(src,~) onSliderChange(k, src));

        uicontrol(pnlDig, 'Style', 'text', 'String', sprintf('D%d\n%s', k, bandShort{k}), ...
            'Units', 'normalized', 'Position', [xPos 0.12 0.14 0.12], ...
            'BackgroundColor', [0.13 0.15 0.19], 'ForegroundColor', [0.85 0.85 0.85], ...
            'FontSize', 8);
    end

    uicontrol(pnlDig, 'Style', 'pushbutton', 'String', 'Hepsi 1x', ...
        'Units', 'normalized', 'Position', [0.03 0.02 0.22 0.09], ...
        'BackgroundColor', [0.24 0.45 0.32], 'ForegroundColor', 'w', ...
        'Callback', @(~,~) setDigitalPreset([1 1 1 1 1 1]));

    uicontrol(pnlDig, 'Style', 'pushbutton', 'String', 'Hepsi 0', ...
        'Units', 'normalized', 'Position', [0.27 0.02 0.22 0.09], ...
        'BackgroundColor', [0.48 0.24 0.24], 'ForegroundColor', 'w', ...
        'Callback', @(~,~) setDigitalPreset([0 0 0 0 0 0]));

    uicontrol(pnlDig, 'Style', 'pushbutton', 'String', 'Sadece Bas', ...
        'Units', 'normalized', 'Position', [0.51 0.02 0.22 0.09], ...
        'BackgroundColor', [0.24 0.34 0.52], 'ForegroundColor', 'w', ...
        'Callback', @(~,~) setDigitalPreset([1.5 1.2 0 0 0 0]));

    uicontrol(pnlDig, 'Style', 'pushbutton', 'String', 'Sadece Tiz', ...
        'Units', 'normalized', 'Position', [0.75 0.02 0.22 0.09], ...
        'BackgroundColor', [0.50 0.38 0.18], 'ForegroundColor', 'w', ...
        'Callback', @(~,~) setDigitalPreset([0 0 0 0.5 1.5 1.5]));

    % =====================================================================
    % SAG ALT: CANLI TELEMETRI & KIYASLAMA RAPORU
    % =====================================================================
    txtStats = uicontrol(fig, 'Style', 'text', ...
        'Units', 'normalized', 'Position', [0.695 0.055 0.295 0.415], ...
        'BackgroundColor', [0.13 0.15 0.19], 'ForegroundColor', [0.92 0.94 0.98], ...
        'FontName', 'Consolas', 'FontSize', 9.0, 'HorizontalAlignment', 'left', ...
        'String', sprintf([ ...
            '1) Kaynak sec: ESP32, Jak/Mik, Hz\n' ...
            '   veya MP3/WAV Ses Dosyasi.\n' ...
            '2) Cikis Cihazi sec ve "Test Sesi" ile\n' ...
            '   hoparlor/kulaklik cikisini dogrula.\n\n' ...
            '3) "Baglan & Baslat" butonuna bas.\n' ...
            '4) D1..D6 surguleri ve Q secenegi ile\n' ...
            '   keskin filtre tepkisini incele.']));

    % =====================================================================
    % DIJITAL 6-BANT IIR FILTRE TASARIMI
    % =====================================================================
    function rebuildDigitalFilters()
        if digQ <= 2.5
            fc1 = min(159.2, 0.45 * Fs);
            K1  = tan(pi * fc1 / Fs);
            bDig{1} = [K1, K1] / (1 + K1);
            aDig{1} = [1, (K1 - 1) / (1 + K1)];
            zDig{1} = zeros(1, 1);

            for idxB = 2:5
                f0 = min(centerFreqs(idxB), 0.45 * Fs);
                w0 = 2 * pi * f0 / Fs;
                al = sin(w0) / (2 * digQ);
                bDig{idxB} = [al, 0, -al] / (1 + al);
                aDig{idxB} = [1, -2 * cos(w0) / (1 + al), (1 - al) / (1 + al)];
                zDig{idxB} = zeros(2, 1);
            end

            fc6 = min(4200, 0.44 * Fs);
            K6  = tan(pi * fc6 / Fs);
            bDig{6} = [1, -1] / (1 + K6);
            aDig{6} = [1, (K6 - 1) / (1 + K6)];
            zDig{6} = zeros(1, 1);
        else
            allF = [centerFreqs, min(4200, 0.44 * Fs)];
            for idxB = 1:6
                f0 = min(allF(idxB), 0.45 * Fs);
                w0 = 2 * pi * f0 / Fs;
                al = sin(w0) / (2 * digQ);
                bDig{idxB} = [al, 0, -al] / (1 + al);
                aDig{idxB} = [1, -2 * cos(w0) / (1 + al), (1 - al) / (1 + al)];
                zDig{idxB} = zeros(2, 1);
            end
        end
    end

    function vDigChunk = processDigitalEQ(vRawChunk)
        [acIn, hpDigState] = filter([1, -1], [1, -0.995], vRawChunk, hpDigState);
        if all(digGains <= 0.001)
            vDigChunk = ones(size(acIn)) * VREF_NOMINAL;
            return;
        end
        ySum = zeros(size(acIn));
        for idxB = 1:6
            [yk, zDig{idxB}] = filter(bDig{idxB}, aDig{idxB}, acIn, zDig{idxB});
            if digGains(idxB) > 0.001
                ySum = ySum + digGains(idxB) * yk;
            end
        end
        vDigChunk = VREF_NOMINAL + ySum;
    end

    % =====================================================================
    % NATIVE MATLAB CANLI SES MOTORU
    % =====================================================================
    function outID = getSelectedOutID()
        idx = get(popOutDev, 'Value');
        if idx >= 1 && idx <= numel(outDevIDs)
            outID = outDevIDs(idx);
        else
            outID = -1;
        end
    end

    function startAudioEngine()
        if ~strcmp(audioEngineType, 'NONE'), return; end
        hpAudState  = -VREF_NOMINAL;
        prevAudSamp = 0;
        ppBuf       = [];

        outIdx = get(popOutDev, 'Value');
        if hasADW && outIdx >= 1 && outIdx <= numel(outDevNames) && outDevIDs(outIdx) ~= -1
            try
                adw = audioDeviceWriter('SampleRate', OUT_FS, 'Device', outDevNames{outIdx});
                audioEngineType = 'ADW';
                audioStatusStr  = 'Native ADW 44.1kHz';
                return;
            catch
                adw = [];
            end
        end

        audioEngineType = 'PLAYER';
        audioStatusStr  = 'Native Player 44.1k';
    end

    function stopAudioEngine()
        if ~isempty(adw)
            try, release(adw); catch, end
            adw = [];
        end
        for idxP = 1:numel(ppPlayers)
            if ~isempty(ppPlayers{idxP})
                try, stop(ppPlayers{idxP}); catch, end
                ppPlayers{idxP} = [];
            end
        end
        ppBuf = [];
        audioEngineType = 'NONE';
        audioStatusStr  = 'KAPALI';
    end

    function pushLiveAudio(vChunk)
        if strcmp(audioEngineType, 'NONE')
            startAudioEngine();
        end

        [acChunk, hpAudState] = filter([1, -1], [1, -0.992], vChunk, hpAudState);
        g = gainOptions(get(popGain, 'Value'));
        sig = tanh(acChunk * g) * 0.85;

        if Fs == OUT_FS
            y44 = sig;
        else
            [y44, prevAudSamp] = fastResample(sig, prevAudSamp, Fs, OUT_FS);
        end

        if strcmp(audioEngineType, 'ADW') && ~isempty(adw)
            adw(y44);
        elseif strcmp(audioEngineType, 'PLAYER')
            ppBuf = [ppBuf; y44]; %#ok<AGROW>
            if numel(ppBuf) >= round(OUT_FS * 0.22)
                nFade = min(88, floor(numel(ppBuf)/4));
                ramp  = linspace(0, 1, nFade).';
                ppBuf(1:nFade) = ppBuf(1:nFade) .* ramp;
                ppBuf(end-nFade+1:end) = ppBuf(end-nFade+1:end) .* flipud(ramp);

                outID = getSelectedOutID();
                if outID ~= -1
                    ppPlayers{ppIdx} = audioplayer(ppBuf, OUT_FS, 16, outID);
                else
                    ppPlayers{ppIdx} = audioplayer(ppBuf, OUT_FS);
                end
                play(ppPlayers{ppIdx});
                ppIdx = mod(ppIdx, numel(ppPlayers)) + 1;
                ppBuf = [];
            end
        end
    end

    % =====================================================================
    % ANA AKIS DONGUSU (ESP32 / JAK-MIK / HZ URETECI / MP3-WAV DOSYA)
    % =====================================================================
    function runLoop()
        srcMode    = get(popSource, 'Value'); % 1:ESP32, 2:Jak, 3:Hz, 4:MP3/WAV
        hannWin    = makeHann(WIN_N);
        winScale   = 2 / sum(hannWin);
        pktTic     = tic;
        pktSamples = 0;
        lastDraw   = tic;
        lastText   = tic;
        audioChunkSec = 0.12;
        genChunkN  = round(Fs * audioChunkSec);

        try
            while ishandle(fig) && isStreaming
                gotPacket = false;

                if srcMode == 1
                    % --- MOD 1: ESP32 SERI PORT ---
                    nAvail = sp.NumBytesAvailable;
                    if nAvail > 0
                        newBytes = read(sp, nAvail, 'uint8');
                        rawByteBuf = [rawByteBuf, uint8(newBytes(:).')]; %#ok<AGROW>
                    end
                    if ~isRecording && numel(rawByteBuf) > PKT_BYTES * 6
                        rawByteBuf = rawByteBuf(end - PKT_BYTES * 3 + 1 : end);
                    end

                    pktDone = 0;
                    while numel(rawByteBuf) >= PKT_BYTES && pktDone < 4
                        hdrIdx = find(rawByteBuf(1:end-1) == 255 & rawByteBuf(2:end) == 255, 1, 'first');
                        if isempty(hdrIdx)
                            rawByteBuf = rawByteBuf(end);
                            break;
                        end
                        if hdrIdx > 1, rawByteBuf(1:hdrIdx-1) = []; end
                        if numel(rawByteBuf) < PKT_BYTES, break; end

                        payload = rawByteBuf(3:PKT_BYTES);
                        rawByteBuf(1:PKT_BYTES) = [];

                        vals = double(typecast(payload, 'uint16'));
                        vRaw = vals(1:2:end).' * (3.3 / 4095);
                        vEq  = vals(2:2:end).' * (3.3 / 4095);
                        vDig = processDigitalEQ(vRaw);

                        pushChunkToBuffers(vRaw, vEq, vDig);
                        gotPacket = true;
                        pktDone = pktDone + 1;
                    end

                elseif srcMode == 2
                    % --- MOD 2: CANLI SES GIRISI (JAK / MIKROFON / STEREO MIX) ---
                    recordblocking(recObj, audioChunkSec);
                    if ~isStreaming || ~ishandle(fig), break; end
                    xAud = getaudiodata(recObj);
                    vRaw = VREF_NOMINAL + xAud * 1.2;
                    vEq  = vRaw;
                    vDig = processDigitalEQ(vRaw);
                    pushChunkToBuffers(vRaw, vEq, vDig);
                    gotPacket = true;

                elseif srcMode == 3
                    % --- MOD 3: DIJITAL SINYAL URETECI (Hz) ---
                    t_c = (0:genChunkN-1).' / Fs;
                    ph  = genPhase + 2 * pi * genFreq * t_c;
                    genPhase = mod(genPhase + 2 * pi * genFreq * (genChunkN / Fs), 2*pi);

                    wType = get(popWave, 'Value');
                    switch wType
                        case 1, xGen = 0.65 * sin(ph);
                        case 2, xGen = 0.65 * sign(sin(ph));
                        case 3, xGen = 0.65 * (2 * (mod(ph, 2*pi) / (2*pi)) - 1);
                        case 4, xGen = 0.45 * (2 * rand(genChunkN, 1) - 1);
                        case 5
                            tAbs = (genSampCount : genSampCount + genChunkN - 1).' / Fs;
                            genSampCount = genSampCount + genChunkN;
                            allF = [centerFreqs, min(4200, 0.44 * Fs)];
                            xGen = zeros(genChunkN, 1);
                            for kf = 1:6
                                xGen = xGen + sin(2 * pi * allF(kf) * tAbs);
                            end
                            xGen = 0.14 * xGen;
                    end

                    vRaw = VREF_NOMINAL + xGen;
                    vEq  = vRaw;
                    vDig = processDigitalEQ(vRaw);
                    pushChunkToBuffers(vRaw, vEq, vDig);
                    gotPacket = true;
                    pause(audioChunkSec * 0.75);

                else
                    % --- MOD 4: MP3 / WAV SES DOSYASI OYNATMA ---
                    tLoop = tic;
                    nFile = numel(fileData);
                    if fileIdx + genChunkN - 1 <= nFile
                        xFile = fileData(fileIdx : fileIdx + genChunkN - 1);
                        fileIdx = fileIdx + genChunkN;
                    else
                        remS = fileData(fileIdx:end);
                        need = genChunkN - numel(remS);
                        xFile = [remS; fileData(1:min(need, nFile))];
                        if numel(xFile) < genChunkN
                            xFile(end+1:genChunkN) = 0;
                        end
                        fileIdx = min(need + 1, nFile);
                    end

                    vRaw = VREF_NOMINAL + xFile * 1.1;
                    vEq  = vRaw;
                    vDig = processDigitalEQ(vRaw);
                    pushChunkToBuffers(vRaw, vEq, vDig);
                    gotPacket = true;

                    elap = toc(tLoop);
                    if elap < audioChunkSec * 0.85
                        pause(audioChunkSec * 0.85 - elap);
                    end
                end

                if gotPacket && toc(lastDraw) >= 0.08
                    lastDraw = tic;
                    doText = (toc(lastText) >= 0.25);
                    if doText, lastText = tic; end
                    updatePlots(hannWin, winScale, doText, srcMode);
                    drawnow limitrate;
                else
                    pause(0.005);
                end
            end
        catch ME
            if ishandle(fig)
                set(txtStats, 'String', sprintf('Akis sirasinda hata:\n%s', ME.message));
            end
            stopStreaming();
        end

        function pushChunkToBuffers(vR, vE, vD)
            nC = numel(vR);
            if nC >= WIN_N
                bufRaw = vR(end-WIN_N+1:end);
                bufEq  = vE(end-WIN_N+1:end);
                bufDig = vD(end-WIN_N+1:end);
            else
                bufRaw = [bufRaw(nC+1:end); vR];
                bufEq  = [bufEq(nC+1:end);  vE];
                bufDig = [bufDig(nC+1:end); vD];
            end

            pktSamples = pktSamples + nC;
            dtFs = toc(pktTic);
            if dtFs >= 0.6
                measuredFs = 0.7 * measuredFs + 0.3 * (pktSamples / dtFs);
                pktSamples = 0;
                pktTic = tic;
            end

            if isRecording
                recRawCells{end+1} = vR; %#ok<AGROW>
                recEqCells{end+1}  = vE; %#ok<AGROW>
                recDigCells{end+1} = vD; %#ok<AGROW>
                recSamples = recSamples + nC;
                if recSamples / Fs >= MAX_REC_SEC
                    onToggleRecord();
                end
            end

            audioMode = get(popAudio, 'Value');
            if ~isRecording && audioMode > 1
                if audioMode == 2
                    pushLiveAudio(vE);
                elseif audioMode == 3
                    pushLiveAudio(vD);
                else
                    pushLiveAudio(vR);
                end
            elseif ~strcmp(audioEngineType, 'NONE')
                stopAudioEngine();
            end
        end
    end

    % =====================================================================
    % HIZLI GRAFIK VE OLCUM GUNCELLEME
    % =====================================================================
    function updatePlots(hannWin, winScale, doText, srcMode)
        dcRaw = mean(bufRaw); dcEq = mean(bufEq); dcDig = mean(bufDig);
        acRaw = bufRaw - dcRaw; acEq = bufEq - dcEq; acDig = bufDig - dcDig;

        tMs = (0:WIN_N-1).' * (1000 / Fs);
        if get(popView, 'Value') == 1
            set(hRawTime, 'XData', tMs, 'YData', bufRaw);
            set(hEqTime,  'XData', tMs, 'YData', bufEq);
            set(hDigTime, 'XData', tMs, 'YData', bufDig);
            yl = ylim(axTime);
            if yl(1) ~= 0 || yl(2) ~= 3.35, ylim(axTime, [0 3.35]); end
            set(hVrefLn, 'Visible', 'on', 'XData', [0 tMs(end)]);
        else
            set(hRawTime, 'XData', tMs, 'YData', acRaw);
            set(hEqTime,  'XData', tMs, 'YData', acEq);
            set(hDigTime, 'XData', tMs, 'YData', acDig);
            peakA = max([0.15, max(abs(acRaw)), max(abs(acEq)), max(abs(acDig))]);
            if peakA > acYMax * 0.92 || peakA < acYMax * 0.30
                acYMax = max(0.20, peakA * 1.25);
                ylim(axTime, [-acYMax acYMax]);
            end
            set(hVrefLn, 'Visible', 'off');
        end

        fAxis = (0:(WIN_N/2))' * (Fs / WIN_N);
        PR = abs(fft(acRaw .* hannWin)) * winScale; PR = PR(1:WIN_N/2+1); PR(1) = 0;
        PE = abs(fft(acEq  .* hannWin)) * winScale; PE = PE(1:WIN_N/2+1); PE(1) = 0;
        PD = abs(fft(acDig .* hannWin)) * winScale; PD = PD(1:WIN_N/2+1); PD(1) = 0;

        set(hRawFft, 'XData', fAxis, 'YData', PR);
        set(hEqFft,  'XData', fAxis, 'YData', PE);
        set(hDigFft, 'XData', fAxis, 'YData', PD);

        peakF = max([0.05, max(PR), max(PE), max(PD)]);
        if peakF > fftYMax * 0.92 || peakF < fftYMax * 0.30
            fftYMax = max(0.08, peakF * 1.25);
            ylim(axFft, [0 fftYMax]);
        end

        edges = getBandEdges(Fs);
        barData = zeros(6, 3);
        for b = 1:6
            mask = (fAxis >= edges(b, 1)) & (fAxis < edges(b, 2));
            if any(mask)
                barData(b, 1) = sqrt(sum(PR(mask).^2) / 2);
                barData(b, 2) = sqrt(sum(PE(mask).^2) / 2);
                barData(b, 3) = sqrt(sum(PD(mask).^2) / 2);
            end
        end
        set(hBars(1), 'YData', barData(:, 1));
        set(hBars(2), 'YData', barData(:, 2));
        set(hBars(3), 'YData', barData(:, 3));

        peakB = max(barData(:));
        if peakB > barYMax * 0.92 || peakB < barYMax * 0.30
            barYMax = max(0.10, peakB * 1.25);
            ylim(axBar, [0 barYMax]);
        end

        if ~doText, return; end

        if isRecording
            set(btnRecord, 'String', sprintf('Kaydi Durdur (%.1f sn)', recSamples / Fs));
        end

        rmsRaw = sqrt(mean(acRaw.^2));
        rmsEq  = sqrt(mean(acEq.^2));
        rmsDig = sqrt(mean(acDig.^2));

        specCorr = sum(PE .* PD) / (norm(PE) * norm(PD) + 1e-9);
        diffRms  = sqrt(mean((acEq - acDig).^2));

        validIdx = find(fAxis >= 25);
        [~, iR] = max(PR(validIdx)); fPeakR = fAxis(validIdx(iR));
        [~, iE] = max(PE(validIdx)); fPeakE = fAxis(validIdx(iE));

        statRaw = checkSignalStatus(bufRaw, dcRaw);
        statEq  = checkSignalStatus(bufEq,  dcEq);
        srcNames = {'ESP32 (COM)', 'Jak/Mik/Sistem', 'Hz Ureteci', 'MP3/WAV Dosya'};

        infoStr = sprintf([ ...
            '=== SISTEM & SES ==================\n' ...
            'Kaynak        : %s\n' ...
            'Aktif / Olc Fs: %5.0f / %5.0f Hz\n' ...
            'Ses Motoru    : %s\n' ...
            'Dijital Q     : %.2f\n\n' ...
            '--- HAM GIRIS ---------------------\n' ...
            'DC: %.2fV | Min/Max: %.2f/%.2fV\n' ...
            'RMS: %.3fV | Tepe: %.0f Hz | %s\n\n' ...
            '--- ANALOG EQ (GPIO 2) ------------\n' ...
            'DC: %.2fV | Min/Max: %.2f/%.2fV\n' ...
            'RMS: %.3fV | Tepe: %.0f Hz | %s\n\n' ...
            '--- KIYASLAMA ---------------------\n' ...
            'Analog / Ham  : %.2fx\n' ...
            'Dijital / Ham : %.2fx (RMS: %.3fV)\n' ...
            'Spektrum Uyum : %%%.1f | Fark: %.3fV'], ...
            srcNames{srcMode}, Fs, measuredFs, audioStatusStr, digQ, ...
            dcRaw, min(bufRaw), max(bufRaw), rmsRaw, fPeakR, statRaw, ...
            dcEq,  min(bufEq),  max(bufEq),  rmsEq,  fPeakE, statEq, ...
            rmsEq / max(rmsRaw, 1e-4), rmsDig / max(rmsRaw, 1e-4), rmsDig, ...
            specCorr * 100, diffRms);

        set(txtStats, 'String', infoStr);
    end

    % =====================================================================
    % CALLBACK FONKSIYONLARI
    % =====================================================================
    function onSourceChange(~, ~)
        m = get(popSource, 'Value');
        set(popPort,     'Visible', ternaryVis(m == 1));
        set(popInDev,    'Visible', ternaryVis(m == 2));
        set(popWave,     'Visible', ternaryVis(m == 3));
        set(edtGenHz,    'Visible', ternaryVis(m == 3));
        set(btnLoadFile, 'Visible', ternaryVis(m == 4));
        set(btnApplyFs,  'Enable',  ternaryVis(m == 1));

        if m == 1
            Fs = 10000;
            set([hEqTime, hEqFft, hBars(2)], 'Visible', 'on');
        else
            if m == 4 && ~isempty(fileData)
                Fs = fileFs;
            else
                Fs = 44100;
            end
            set([hEqTime, hEqFft, hBars(2)], 'Visible', 'off');
            if get(popAudio, 'Value') == 2 || (m == 4 && get(popAudio, 'Value') == 1)
                set(popAudio, 'Value', 3); % Dijital EQ dinlemeye gec
            end
        end
        set(edtFs, 'String', num2str(Fs));
        xlim(axFft, [0 min(Fs/2, 6000)]);
        rebuildDigitalFilters();
    end

    function onLoadFile(~, ~)
        [fName, fPath] = uigetfile( ...
            {'*.mp3;*.wav;*.flac;*.m4a', 'Ses Dosyalari (*.mp3, *.wav, *.flac, *.m4a)'}, ...
            'Oynatilacak Ses Dosyasini Secin');
        if isequal(fName, 0), return; end
        try
            [rawAud, fFs] = audioread(fullfile(fPath, fName));
            if size(rawAud, 2) > 1
                fileData = mean(rawAud, 2);
            else
                fileData = rawAud;
            end
            fileFs = fFs;
            fileIdx = 1;
            fileNameStr = fName;
            Fs = fileFs;
            set(edtFs, 'String', num2str(Fs));
            set(lblFileInfo, 'String', sprintf('Yuklu: %s (%d Hz, %.1f sn)', ...
                fName, fileFs, numel(fileData)/fileFs));
            xlim(axFft, [0 min(Fs/2, 6000)]);
            rebuildDigitalFilters();
        catch ME
            errordlg(sprintf('Dosya okunamadi:\n%s', ME.message), 'Dosya Hatasi');
        end
    end

    function onGenHzChange(~, ~)
        v = str2double(get(edtGenHz, 'String'));
        if ~isnan(v) && v >= 20 && v <= 20000
            genFreq = v;
        else
            set(edtGenHz, 'String', num2str(genFreq));
        end
    end

    function onTestAudio(~, ~)
        try
            tBeep = (0 : round(OUT_FS * 0.35) - 1).' / OUT_FS;
            env   = sin(pi * tBeep / tBeep(end));
            yBeep = 0.35 * sin(2 * pi * 440 * tBeep) .* env;
            outID = getSelectedOutID();
            if outID ~= -1
                testPlayer = audioplayer(yBeep, OUT_FS, 16, outID);
            else
                testPlayer = audioplayer(yBeep, OUT_FS);
            end
            play(testPlayer);
        catch ME
            errordlg(sprintf('Test sesi calinamadi:\n%s', ME.message), 'Ses Hatasi');
        end
    end

    function onSliderChange(idx, src)
        v = get(src, 'Value');
        digGains(idx) = v;
        set(lblDigVal(idx), 'String', sprintf('%.2f', v));
    end

    function setDigitalPreset(vals)
        digGains = vals;
        for k = 1:6
            set(sldDig(k), 'Value', vals(k));
            set(lblDigVal(k), 'String', sprintf('%.2f', vals(k)));
        end
    end

    function onChangeQ(~, ~)
        digQ = qOptions(get(popQ, 'Value'));
        rebuildDigitalFilters();
    end

    function onToggleDigVis(~, ~)
        vis = ternaryVis(get(chkShowDig, 'Value'));
        set([hDigTime, hDigFft, hBars(3)], 'Visible', vis);
    end

    function onRefreshAll(~, ~)
        items = get(popPort, 'String');
        curSel = items{get(popPort, 'Value')};
        [newList, newIdx] = buildPortList(curSel);
        set(popPort, 'String', newList, 'Value', newIdx);

        [inDevNames, inDevIDs, outDevNames, outDevIDs] = scanAudioDevices();
        set(popInDev,  'String', inDevNames,  'Value', 1);
        set(popOutDev, 'String', outDevNames, 'Value', 1);
    end

    function onAudioModeChange(~, ~)
        if get(popAudio, 'Value') == 1
            stopAudioEngine();
        elseif isStreaming && ~isRecording
            stopAudioEngine();
            startAudioEngine();
        end
    end

    function onToggleStream(~, ~)
        if ~isStreaming
            srcMode = get(popSource, 'Value');

            if srcMode == 4
                if isempty(fileData)
                    errordlg('Lutfen once "Dosya Sec (.mp3/.wav)" butonundan bir ses dosyasi secin!', 'Dosya Secilmedi');
                    return;
                end
                Fs = fileFs;
                set(edtFs, 'String', num2str(Fs));
                fileIdx = 1;
            end

            if Fs >= 22050, WIN_N = 4096; else, WIN_N = 1024; end
            bufRaw = ones(WIN_N, 1) * VREF_NOMINAL;
            bufEq  = ones(WIN_N, 1) * VREF_NOMINAL;
            bufDig = ones(WIN_N, 1) * VREF_NOMINAL;
            xlim(axTime, [0 (WIN_N-1)*(1000/Fs)]);
            xlim(axFft, [0 min(Fs/2, 6000)]);
            rebuildDigitalFilters();

            if srcMode == 1
                items = get(popPort, 'String');
                portStr = items{get(popPort, 'Value')};
                try
                    try
                        oldSp = serialportfind("Port", portStr);
                        if ~isempty(oldSp), delete(oldSp); end
                    catch
                    end
                    sp = serialport(portStr, BAUD_RATE, 'Timeout', 1);
                    pause(0.20);
                    flush(sp);
                    write(sp, uint8('S'), 'uint8');
                catch ME
                    errordlg(sprintf('Port acilamadi (%s)!\n\n%s', portStr, ME.message), 'Port Hatasi');
                    stopStreaming();
                    return;
                end
            elseif srcMode == 2
                inIdx = get(popInDev, 'Value');
                if inDevIDs(inIdx) == -1
                    errordlg('Gecerli bir ses giris cihazi bulunamadi!', 'Cihaz Hatasi');
                    return;
                end
                try
                    recObj = audiorecorder(Fs, 16, 1, inDevIDs(inIdx));
                catch ME
                    errordlg(sprintf('Giris cihazi acilamadi!\n\n%s', ME.message), 'Cihaz Hatasi');
                    return;
                end
            end

            rawByteBuf = uint8([]);
            genPhase = 0;
            genSampCount = 0;
            isStreaming = true;
            set(btnStream, 'String', 'Durdur & Kes', 'BackgroundColor', [0.78 0.22 0.22]);
            set(btnRecord, 'Enable', 'on');
            set([popSource, popPort, popInDev, btnLoadFile, btnRefresh], 'Enable', 'off');

            if get(popAudio, 'Value') > 1
                startAudioEngine();
            end

            runLoop();
        else
            stopStreaming();
        end
    end

    function stopStreaming()
        if isRecording, onToggleRecord(); end
        isStreaming = false;
        stopAudioEngine();
        if ~isempty(sp)
            try, write(sp, uint8('X'), 'uint8'); pause(0.05); catch, end
            try, delete(sp); catch, end
            sp = [];
        end
        recObj = [];
        if ishandle(fig)
            set(btnStream, 'String', 'Baglan & Baslat', 'BackgroundColor', [0.16 0.62 0.34]);
            set(btnRecord, 'Enable', 'off', 'String', 'Kaydi Baslat', 'BackgroundColor', [0.22 0.45 0.78]);
            set([popSource, popPort, popInDev, btnLoadFile, btnRefresh], 'Enable', 'on');
        end
    end

    function onToggleRecord(~, ~)
        if ~isRecording
            stopAudioEngine();
            recRawCells = {}; recEqCells = {}; recDigCells = {};
            recSamples = 0;
            isRecording = true;
            set(btnRecord, 'String', 'Kaydi Durdur (0.0 sn)', 'BackgroundColor', [0.85 0.25 0.15]);
        else
            isRecording = false;
            set(btnRecord, 'String', 'Kaydi Baslat', 'BackgroundColor', [0.22 0.45 0.78]);
            if recSamples > 0
                rawAll = vertcat(recRawCells{:});
                eqAll  = vertcat(recEqCells{:});
                digAll = vertcat(recDigCells{:});
                openRecordInspector(rawAll, eqAll, digAll, Fs, centerFreqs, bandNames, getSelectedOutID());
            end
        end
    end

    function onManualFs(~, ~)
        val = str2double(get(edtFs, 'String'));
        if ~isnan(val) && val >= 2000 && val <= 48000
            Fs = round(val);
            set(edtFs, 'String', num2str(Fs));
            xlim(axFft, [0 min(Fs/2, 6000)]);
            xlim(axTime, [0 (WIN_N-1)*(1000/Fs)]);
            rebuildDigitalFilters();
        else
            set(edtFs, 'String', num2str(Fs));
        end
    end

    function onApplyMeasuredFs(~, ~)
        if measuredFs >= 2000 && measuredFs <= 48000
            Fs = round(measuredFs);
            set(edtFs, 'String', num2str(Fs));
            xlim(axFft, [0 min(Fs/2, 6000)]);
            xlim(axTime, [0 (WIN_N-1)*(1000/Fs)]);
            rebuildDigitalFilters();
        end
    end

    function onClose(~, ~)
        stopStreaming();
        delete(fig);
    end
end

% =========================================================================
% YARDIMCI FONKSIYONLAR
% =========================================================================
function [inNames, inIDs, outNames, outIDs] = scanAudioDevices()
    clear audiodevinfo;
    d = audiodevinfo;
    if ~isempty(d.input)
        inNames = {d.input.Name}; inIDs = [d.input.ID];
    else
        inNames = {'Giris Cihazi Yok'}; inIDs = -1;
    end
    if ~isempty(d.output)
        outNames = {d.output.Name}; outIDs = [d.output.ID];
    else
        outNames = {'Cikis Cihazi Yok'}; outIDs = -1;
    end
end

function [yOut, lastSamp] = fastResample(x, prevSamp, fsIn, fsOut)
    nIn  = numel(x);
    nOut = max(1, round(nIn * fsOut / fsIn));
    src  = [prevSamp; x];
    pos  = 1 + ((1:nOut).' / nOut) * nIn;
    idx0 = floor(pos);
    idx0(idx0 > nIn) = nIn;
    frac = pos - idx0;
    yOut = src(idx0) .* (1 - frac) + src(idx0 + 1) .* frac;
    lastSamp = x(end);
end

function [portList, idx] = buildPortList(preferPort)
    p = serialportlist("all");
    if isempty(p)
        portList = {preferPort}; idx = 1;
    else
        portList = cellstr(p(:));
        idx = find(strcmpi(portList, preferPort), 1);
        if isempty(idx), idx = numel(portList); end
    end
end

function w = makeHann(n)
    if n <= 1, w = 1;
    else, w = 0.5 * (1 - cos(2 * pi * (0:n-1).' / (n - 1)));
    end
end

function edges = getBandEdges(Fs)
    nyq = Fs / 2;
    b5High = min(4200, nyq - 350);
    b6High = min(6000, nyq - 30);
    if b5High <= 2400, b5High = nyq * 0.80; end
    if b6High <= b5High + 50, b6High = nyq - 10; end
    edges = [20, 180; 180, 472; 472, 1023; 1023, 2232; 2232, b5High; b5High, b6High];
end

function status = checkSignalStatus(v, dc)
    if max(v) >= 3.22, status = 'UST KIRPMA!';
    elseif min(v) <= 0.08, status = 'ALT KIRPMA!';
    elseif abs(dc - 1.57) > 0.18, status = 'DC KAYIK!';
    else, status = 'TEMIZ';
    end
end

function s = ternaryVis(v)
    if v, s = 'on'; else, s = 'off'; end
end

% =========================================================================
% 3 KANALLI KAYIT INCELEYICI
% =========================================================================
function openRecordInspector(rawAll, eqAll, digAll, Fs, centerFreqs, bandNames, outID)
    N = numel(rawAll);
    t = (0:N-1).' / Fs;
    durTotal = t(end);
    playerObj = [];

    fRec = figure('Name', sprintf('Kayit Inceleyici (Analog vs Dijital) — %.2f sn', durTotal), ...
        'NumberTitle', 'off', 'Color', [0.10 0.11 0.14], ...
        'Position', [110 75 1260 750], 'CloseRequestFcn', @onCloseRec);

    uicontrol(fRec, 'Style', 'pushbutton', 'String', 'Ham Cal', ...
        'Units', 'normalized', 'Position', [0.015 0.935 0.095 0.045], ...
        'BackgroundColor', [0.15 0.48 0.82], 'ForegroundColor', 'w', ...
        'FontWeight', 'bold', 'Callback', @(~,~) playSegment(rawAll));

    uicontrol(fRec, 'Style', 'pushbutton', 'String', 'Analog EQ Cal', ...
        'Units', 'normalized', 'Position', [0.118 0.935 0.110 0.045], ...
        'BackgroundColor', [0.85 0.30 0.22], 'ForegroundColor', 'w', ...
        'FontWeight', 'bold', 'Callback', @(~,~) playSegment(eqAll));

    uicontrol(fRec, 'Style', 'pushbutton', 'String', 'Dijital EQ Cal', ...
        'Units', 'normalized', 'Position', [0.236 0.935 0.110 0.045], ...
        'BackgroundColor', [0.16 0.64 0.34], 'ForegroundColor', 'w', ...
        'FontWeight', 'bold', 'Callback', @(~,~) playSegment(digAll));

    uicontrol(fRec, 'Style', 'pushbutton', 'String', 'Durdur', ...
        'Units', 'normalized', 'Position', [0.354 0.935 0.070 0.045], ...
        'BackgroundColor', [0.35 0.37 0.42], 'ForegroundColor', 'w', ...
        'FontWeight', 'bold', 'Callback', @(~,~) stopAudio());

    chkHam = uicontrol(fRec, 'Style', 'checkbox', 'String', 'Ham', 'Value', 1, ...
        'Units', 'normalized', 'Position', [0.435 0.942 0.052 0.032], ...
        'BackgroundColor', [0.10 0.11 0.14], 'ForegroundColor', [0.3 0.75 1]);

    chkEq = uicontrol(fRec, 'Style', 'checkbox', 'String', 'Analog', 'Value', 1, ...
        'Units', 'normalized', 'Position', [0.490 0.942 0.062 0.032], ...
        'BackgroundColor', [0.10 0.11 0.14], 'ForegroundColor', [1 0.4 0.3]);

    chkDig = uicontrol(fRec, 'Style', 'checkbox', 'String', 'Dijital', 'Value', 1, ...
        'Units', 'normalized', 'Position', [0.555 0.942 0.062 0.032], ...
        'BackgroundColor', [0.10 0.11 0.14], 'ForegroundColor', [0.3 0.95 0.5]);

    uicontrol(fRec, 'Style', 'pushbutton', 'String', 'Secili Araligi Analiz Et', ...
        'Units', 'normalized', 'Position', [0.625 0.935 0.140 0.045], ...
        'BackgroundColor', [0.16 0.62 0.50], 'ForegroundColor', 'w', ...
        'FontWeight', 'bold', 'Callback', @(~,~) analyzeRange(false));

    uicontrol(fRec, 'Style', 'pushbutton', 'String', 'Tum Kayit', ...
        'Units', 'normalized', 'Position', [0.772 0.935 0.085 0.045], ...
        'BackgroundColor', [0.22 0.50 0.75], 'ForegroundColor', 'w', ...
        'FontWeight', 'bold', 'Callback', @(~,~) analyzeRange(true));

    uicontrol(fRec, 'Style', 'pushbutton', 'String', 'Kaydet (.mat)', ...
        'Units', 'normalized', 'Position', [0.865 0.935 0.105 0.045], ...
        'BackgroundColor', [0.72 0.54 0.16], 'ForegroundColor', 'w', ...
        'FontWeight', 'bold', 'Callback', @onSaveMat);

    axT = axes('Parent', fRec, 'Position', [0.055 0.555 0.915 0.340], ...
        'Color', [0.06 0.07 0.09], 'XColor', [0.85 0.85 0.85], 'YColor', [0.85 0.85 0.85]);
    hold(axT, 'on'); grid(axT, 'on');
    set(axT, 'GridColor', [0.3 0.33 0.4], 'GridAlpha', 0.45);
    pR = plot(axT, t, rawAll, 'Color', [0.22 0.65 1.0]);
    pE = plot(axT, t, eqAll,  'Color', [1.0 0.32 0.25]);
    pD = plot(axT, t, digAll, 'Color', [0.22 0.92 0.45]);
    plot(axT, [0 durTotal], [1.57 1.57], '--', 'Color', [0.5 0.5 0.5], 'HandleVisibility', 'off');
    xlabel(axT, 'Zaman (sn)', 'Color', 'w');
    ylabel(axT, 'Voltaj (V)', 'Color', 'w');
    title(axT, sprintf('Kayit Dalga Sekli (%.2f sn | %d ornek/kanal)', durTotal, N), 'Color', 'w');
    xlim(axT, [0 durTotal]); ylim(axT, [0 3.35]);
    legend(axT, {'Ham', 'Analog EQ', 'Dijital EQ'}, ...
        'TextColor', 'w', 'Color', [0.12 0.14 0.18], 'Orientation', 'horizontal');

    axF = axes('Parent', fRec, 'Position', [0.055 0.085 0.585 0.380], ...
        'Color', [0.06 0.07 0.09], 'XColor', [0.85 0.85 0.85], 'YColor', [0.85 0.85 0.85]);
    hold(axF, 'on'); grid(axF, 'on');
    set(axF, 'GridColor', [0.3 0.33 0.4], 'GridAlpha', 0.45);
    for k = 1:numel(centerFreqs)
        plot(axF, [centerFreqs(k) centerFreqs(k)], [0 5], ':', ...
            'Color', [0.85 0.72 0.25], 'HandleVisibility', 'off');
    end
    hFftR = plot(axF, [0 1], [0 0], 'Color', [0.22 0.65 1.0], 'LineWidth', 1.0);
    hFftE = plot(axF, [0 1], [0 0], 'Color', [1.0 0.32 0.25], 'LineWidth', 1.2);
    hFftD = plot(axF, [0 1], [0 0], 'Color', [0.22 0.92 0.45], 'LineWidth', 1.2);
    xlabel(axF, 'Frekans (Hz)', 'Color', 'w');
    ylabel(axF, 'Genlik (V)', 'Color', 'w');
    xlim(axF, [0 min(Fs/2, 6000)]);
    legend(axF, {'Ham FFT', 'Analog EQ FFT', 'Dijital EQ FFT'}, ...
        'TextColor', 'w', 'Color', [0.12 0.14 0.18], 'Orientation', 'horizontal');

    set(chkHam, 'Callback', @(~,~) set([pR hFftR], 'Visible', ternaryVis(get(chkHam,'Value'))));
    set(chkEq,  'Callback', @(~,~) set([pE hFftE], 'Visible', ternaryVis(get(chkEq,'Value'))));
    set(chkDig, 'Callback', @(~,~) set([pD hFftD], 'Visible', ternaryVis(get(chkDig,'Value'))));

    txtRep = uicontrol(fRec, 'Style', 'text', ...
        'Units', 'normalized', 'Position', [0.660 0.085 0.310 0.380], ...
        'BackgroundColor', [0.13 0.15 0.19], 'ForegroundColor', [0.92 0.94 0.98], ...
        'FontName', 'Consolas', 'FontSize', 9.0, 'HorizontalAlignment', 'left');

    analyzeRange(true);

    function [i1, i2] = currentIndices()
        xl = xlim(axT);
        i1 = max(1, floor(xl(1) * Fs) + 1);
        i2 = min(N, ceil(xl(2) * Fs) + 1);
        if i2 <= i1 + 16, i1 = 1; i2 = N; end
    end

    function analyzeRange(resetFull)
        if resetFull, xlim(axT, [0 durTotal]); end
        [i1, i2] = currentIndices();
        segR = rawAll(i1:i2); segE = eqAll(i1:i2); segD = digAll(i1:i2);
        L = numel(segR);

        acR = segR - mean(segR); acE = segE - mean(segE); acD = segD - mean(segD);
        w = makeHann(L); sc = 2 / sum(w);

        f  = (0:floor(L/2))' * (Fs / L);
        PR = abs(fft(acR .* w)) * sc; PR = PR(1:numel(f)); PR(1) = 0;
        PE = abs(fft(acE .* w)) * sc; PE = PE(1:numel(f)); PE(1) = 0;
        PD = abs(fft(acD .* w)) * sc; PD = PD(1:numel(f)); PD(1) = 0;

        set(hFftR, 'XData', f, 'YData', PR);
        set(hFftE, 'XData', f, 'YData', PE);
        set(hFftD, 'XData', f, 'YData', PD);
        xlim(axF, [0 min(Fs/2, 6000)]);
        ylim(axF, [0 max([0.05, max(PR)*1.15, max(PE)*1.15, max(PD)*1.15])]);
        title(axF, sprintf('FFT Spektrumu (%.2f — %.2f sn)', t(i1), t(i2)), 'Color', 'w');

        edges = getBandEdges(Fs);
        bStr = '';
        for b = 1:6
            m = (f >= edges(b,1)) & (f < edges(b,2));
            rR = sqrt(sum(PR(m).^2)/2);
            rE = sqrt(sum(PE(m).^2)/2);
            rD = sqrt(sum(PD(m).^2)/2);
            bStr = sprintf('%s%-9s A:%.2fx | D:%.2fx\n', ...
                bStr, bandNames{b}, rE/max(rR,1e-4), rD/max(rR,1e-4));
        end

        specCorr = sum(PE .* PD) / (norm(PE) * norm(PD) + 1e-9);
        rmsR = sqrt(mean(acR.^2)); rmsE = sqrt(mean(acE.^2)); rmsD = sqrt(mean(acD.^2));

        rep = sprintf([ ...
            'Aralik: %.2f - %.2f sn (Fs=%d Hz)\n' ...
            '---------------------------------\n' ...
            'HAM     RMS: %.3f V (%s)\n' ...
            'ANALOG  RMS: %.3f V (%.2fx | %s)\n' ...
            'DIJITAL RMS: %.3f V (%.2fx)\n' ...
            'Analog-Dijital Spektrum Uyum: %%%.1f\n\n' ...
            '--- Bant Bazli (A:Analog D:Dijital) ---\n%s'], ...
            t(i1), t(i2), round(Fs), ...
            rmsR, checkSignalStatus(segR, mean(segR)), ...
            rmsE, rmsE/max(rmsR,1e-4), checkSignalStatus(segE, mean(segE)), ...
            rmsD, rmsD/max(rmsR,1e-4), specCorr*100, bStr);
        set(txtRep, 'String', rep);
    end

    function playSegment(sigAll)
        stopAudio();
        [i1, i2] = currentIndices();
        seg = sigAll(i1:i2);
        seg = seg - mean(seg);
        mx = max(abs(seg));
        if mx > 1e-4, seg = 0.85 * (seg / mx); end
        if Fs == 44100
            seg44 = seg;
        else
            [seg44, ~] = fastResample(seg, 0, Fs, 44100);
        end
        if outID ~= -1
            playerObj = audioplayer(seg44, 44100, 16, outID);
        else
            playerObj = audioplayer(seg44, 44100);
        end
        play(playerObj);
    end

    function stopAudio()
        if ~isempty(playerObj)
            try, stop(playerObj); catch, end
        end
    end

    function onSaveMat(~, ~)
        fname = sprintf('eq_analog_dijital_%s.mat', datestr(now, 'yyyymmdd_HHMMSS'));
        [file, path] = uiputfile(fname, 'Kaydi .mat olarak kaydet');
        if isequal(file, 0), return; end
        save(fullfile(path, file), 'rawAll', 'eqAll', 'digAll', 'Fs', 't');
        msgbox(['Kaydedildi: ' fullfile(path, file)], 'Basarili');
    end

    function onCloseRec(~, ~)
        stopAudio();
        delete(fRec);
    end
end