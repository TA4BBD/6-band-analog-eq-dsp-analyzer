function eq_analizor_v3(comPort)
% 6-Bant Analog vs Dijital EQ & Canli FFT Analizoru (v3 - Hizli & Toolbox'siz)
% - Kasmayan 12 FPS cizim motoru + seri port gecikme temizleyici
% - Native MATLAB canli ses motoru (ADW / 4-yuvali audioplayer) + Test Sesi
% - 6-Bant IIR Dijital Ekolayzir (Ham GPIO 1 uzerinden Analog GPIO 2 ile canli kiyas)
% - Serbest sureli Kaydi Baslat / Durdur ve 3 kanalli (Ham / Analog / Dijital) inceleyici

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
    rawByteBuf   = uint8([]);

    % Canli grafik tamponlari (1024 ornek = ~102 ms -> hizli cizim, 9.8 Hz FFT cozunurlugu)
    WIN_N        = 1024;
    bufRaw       = ones(WIN_N, 1) * VREF_NOMINAL;
    bufEq        = ones(WIN_N, 1) * VREF_NOMINAL;
    bufDig       = ones(WIN_N, 1) * VREF_NOMINAL;

    % Eksen histerezis limitleri (her karede ylim cizimini onler)
    acYMax       = 0.50;
    fftYMax      = 0.30;
    barYMax      = 0.25;

    % Kayit tamponlari
    recRawCells  = {};
    recEqCells   = {};
    recDigCells  = {};
    recSamples   = 0;

    % Dijital EQ parametreleri ve IIR filtre durumlari
    bandShort    = {'159', '323', '690', '1.5k', '3.3k', '4.2k*'};
    bandNames    = {'P1 (159)', 'P2 (323)', 'P3 (690)', ...
                    'P4 (1.5k)', 'P5 (3.3k)', 'P6 (7.2k*)'};
    centerFreqs  = [159.2, 322.9, 689.8, 1517.5, 3283.1];
    digGains     = ones(1, 6);    % 0.0 .. 2.0 (1.0 = donanim tam acik esdegeri)
    qOptions     = [1.05, 2.20, 4.00];
    digQ         = 1.05;
    bDig         = cell(1, 6);
    aDig         = cell(1, 6);
    zDig         = cell(1, 6);
    hpDigState   = -VREF_NOMINAL;
    rebuildDigitalFilters();

    % Canli ses motoru (Native MATLAB: ADW varsa o, yoksa 4-yuvali audioplayer)
    hasADW          = (exist('audioDeviceWriter', 'file') == 2);
    audioEngineType = 'NONE';     % 'ADW', 'PLAYER', 'NONE'
    audioStatusStr  = 'KAPALI';
    adw             = [];
    ppPlayers       = cell(1, 4);
    ppIdx           = 1;
    ppBuf           = [];
    hpAudState      = -VREF_NOMINAL;
    prevAudSamp     = 0;
    gainOptions     = [1, 2, 3, 5, 8];
    testPlayer      = [];

    [portList, defIdx] = buildPortList(comPort);

    % =====================================================================
    % ANA ARAYUZ (GUI)
    % =====================================================================
    fig = figure('Name', '6-Bant Analog vs Dijital EQ & Canli FFT Analizoru v3', ...
        'NumberTitle', 'off', 'Color', [0.10 0.11 0.14], ...
        'Position', [60 45 1360 800], 'CloseRequestFcn', @onClose);

    % --- Ust Kontrol Cubugu ---
    uicontrol(fig, 'Style', 'text', 'String', 'Port:', ...
        'Units', 'normalized', 'Position', [0.008 0.946 0.026 0.032], ...
        'BackgroundColor', [0.10 0.11 0.14], 'ForegroundColor', 'w', ...
        'FontWeight', 'bold', 'HorizontalAlignment', 'left');

    popPort = uicontrol(fig, 'Style', 'popupmenu', ...
        'String', portList, 'Value', defIdx, ...
        'Units', 'normalized', 'Position', [0.035 0.949 0.058 0.032], ...
        'BackgroundColor', [0.18 0.20 0.24], 'ForegroundColor', 'w', ...
        'FontWeight', 'bold');

    btnRefresh = uicontrol(fig, 'Style', 'pushbutton', 'String', 'Yenile', ...
        'Units', 'normalized', 'Position', [0.096 0.947 0.040 0.036], ...
        'BackgroundColor', [0.28 0.30 0.36], 'ForegroundColor', 'w', ...
        'Callback', @onRefreshPorts);

    btnStream = uicontrol(fig, 'Style', 'pushbutton', 'String', 'Baglan & Baslat', ...
        'Units', 'normalized', 'Position', [0.140 0.946 0.092 0.038], ...
        'BackgroundColor', [0.16 0.62 0.34], 'ForegroundColor', 'w', ...
        'FontWeight', 'bold', 'Callback', @onToggleStream);

    btnRecord = uicontrol(fig, 'Style', 'pushbutton', 'String', 'Kaydi Baslat', ...
        'Units', 'normalized', 'Position', [0.236 0.946 0.120 0.038], ...
        'BackgroundColor', [0.22 0.45 0.78], 'ForegroundColor', 'w', ...
        'FontWeight', 'bold', 'Enable', 'off', 'Callback', @onToggleRecord);

    popView = uicontrol(fig, 'Style', 'popupmenu', ...
        'String', {'DC (0-3.3V)', 'AC (Sifir)'}, ...
        'Units', 'normalized', 'Position', [0.362 0.949 0.078 0.032], ...
        'BackgroundColor', [0.18 0.20 0.24], 'ForegroundColor', 'w');

    uicontrol(fig, 'Style', 'text', 'String', 'Ses:', ...
        'Units', 'normalized', 'Position', [0.443 0.946 0.026 0.032], ...
        'BackgroundColor', [0.10 0.11 0.14], 'ForegroundColor', 'w', ...
        'HorizontalAlignment', 'right');

    popAudio = uicontrol(fig, 'Style', 'popupmenu', ...
        'String', {'Sessiz (Grafik)', 'Analog EQ (GPIO 2)', 'Dijital EQ (Yazilim)', 'Ham (GPIO 1)'}, ...
        'Units', 'normalized', 'Position', [0.471 0.949 0.118 0.032], ...
        'BackgroundColor', [0.18 0.20 0.24], 'ForegroundColor', 'w', ...
        'Callback', @onAudioModeChange);

    popGain = uicontrol(fig, 'Style', 'popupmenu', ...
        'String', {'1x', '2x', '3x', '5x', '8x'}, 'Value', 3, ...
        'Units', 'normalized', 'Position', [0.592 0.949 0.040 0.032], ...
        'BackgroundColor', [0.18 0.20 0.24], 'ForegroundColor', [1.0 0.85 0.35], ...
        'FontWeight', 'bold');

    uicontrol(fig, 'Style', 'pushbutton', 'String', 'Test Sesi', ...
        'Units', 'normalized', 'Position', [0.636 0.947 0.058 0.036], ...
        'BackgroundColor', [0.45 0.32 0.65], 'ForegroundColor', 'w', ...
        'FontWeight', 'bold', 'Callback', @onTestAudio);

    uicontrol(fig, 'Style', 'text', 'String', 'Fs:', ...
        'Units', 'normalized', 'Position', [0.700 0.946 0.022 0.032], ...
        'BackgroundColor', [0.10 0.11 0.14], 'ForegroundColor', 'w', ...
        'HorizontalAlignment', 'right');

    edtFs = uicontrol(fig, 'Style', 'edit', 'String', num2str(Fs), ...
        'Units', 'normalized', 'Position', [0.724 0.948 0.052 0.034], ...
        'BackgroundColor', [0.18 0.20 0.24], 'ForegroundColor', [0.4 0.95 0.6], ...
        'FontWeight', 'bold', 'Callback', @onManualFs);

    uicontrol(fig, 'Style', 'pushbutton', 'String', 'Olculen Fs Uygula', ...
        'Units', 'normalized', 'Position', [0.780 0.946 0.108 0.038], ...
        'BackgroundColor', [0.55 0.42 0.15], 'ForegroundColor', 'w', ...
        'FontWeight', 'bold', 'Callback', @onApplyMeasuredFs);

    chkShowDig = uicontrol(fig, 'Style', 'checkbox', 'String', 'Dijital EQ', 'Value', 1, ...
        'Units', 'normalized', 'Position', [0.895 0.948 0.095 0.032], ...
        'BackgroundColor', [0.10 0.11 0.14], 'ForegroundColor', [0.25 0.95 0.45], ...
        'FontWeight', 'bold', 'Callback', @onToggleDigVis);

    % --- Grafik 1: Canli Osiloskop ---
    axTime = axes('Parent', fig, 'Position', [0.050 0.675 0.630 0.235], ...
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
    legend(axTime, {'Ham (GPIO 1)', 'Analog EQ (GPIO 2)', 'Dijital EQ'}, ...
        'TextColor', 'w', 'Color', [0.12 0.14 0.18], 'EdgeColor', [0.3 0.3 0.3], ...
        'Location', 'northeast', 'Orientation', 'horizontal');

    % --- Grafik 2: Canli FFT Spektrumu ---
    axFft = axes('Parent', fig, 'Position', [0.050 0.375 0.630 0.235], ...
        'Color', [0.06 0.07 0.09], 'XColor', [0.8 0.8 0.8], 'YColor', [0.8 0.8 0.8]);
    hold(axFft, 'on'); grid(axFft, 'on');
    set(axFft, 'GridColor', [0.28 0.31 0.38], 'GridAlpha', 0.45);
    % Hizli statik merkez frekans cizgileri (xline yerine plot -> kasmaz)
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
    axBar = axes('Parent', fig, 'Position', [0.050 0.065 0.630 0.240], ...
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
    % SAG UST: DIJITAL EKOLAYZIR KONTROL PANELI (6 SURGU + Q + HAZIR AYAR)
    % =====================================================================
    pnlDig = uipanel('Parent', fig, 'Title', ' Dijital Ekolayzir (Ham -> IIR 6-Bant) ', ...
        'Units', 'normalized', 'Position', [0.695 0.505 0.295 0.405], ...
        'BackgroundColor', [0.13 0.15 0.19], 'ForegroundColor', [0.30 0.95 0.55], ...
        'FontWeight', 'bold', 'FontSize', 10);

    uicontrol(pnlDig, 'Style', 'text', 'String', 'Filtre Keskinligi (Q):', ...
        'Units', 'normalized', 'Position', [0.03 0.87 0.38 0.09], ...
        'BackgroundColor', [0.13 0.15 0.19], 'ForegroundColor', 'w', ...
        'HorizontalAlignment', 'left');

    popQ = uicontrol(pnlDig, 'Style', 'popupmenu', ...
        'String', {'Donanim Esit (Q=1.05)', 'Orta Dar (Q=2.2)', 'Keskin (Q=4.0)'}, ...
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

    % Hazir Dijital EQ butonlari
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
    % SAG ALT: CANLI TELEMETRI & ANALOG vs DIJITAL KIYASLAMA RAPORU
    % =====================================================================
    txtStats = uicontrol(fig, 'Style', 'text', ...
        'Units', 'normalized', 'Position', [0.695 0.065 0.295 0.425], ...
        'BackgroundColor', [0.13 0.15 0.19], 'ForegroundColor', [0.92 0.94 0.98], ...
        'FontName', 'Consolas', 'FontSize', 9.0, 'HorizontalAlignment', 'left', ...
        'String', sprintf([ ...
            '1) Once "Test Sesi" butonuna basip\n' ...
            '   hoparlorden bip sesi duydugunu dogrula.\n\n' ...
            '2) COM11 secili iken "Baglan & Baslat"\n' ...
            '   butonuna bas.\n\n' ...
            '3) Sag ustteki D1..D6 surguleriyle\n' ...
            '   Dijital EQ ile Analog EQ kiyasla.']));

    % =====================================================================
    % DIJITAL 6-BANT IIR FILTRE TASARIMI (SIFIR TOOLBOX)
    % =====================================================================
    function rebuildDigitalFilters()
        % Bant 1: 1. Derece LPF (fc = 159.2 Hz)
        fc1 = min(159.2, 0.45 * Fs);
        K1  = tan(pi * fc1 / Fs);
        bDig{1} = [K1, K1] / (1 + K1);
        aDig{1} = [1, (K1 - 1) / (1 + K1)];
        zDig{1} = zeros(1, 1);

        % Bant 2..5: 2. Derece BPF (323, 690, 1517, 3283 Hz, sabit 0 dB tepe)
        for idxB = 2:5
            f0 = min(centerFreqs(idxB), 0.45 * Fs);
            w0 = 2 * pi * f0 / Fs;
            al = sin(w0) / (2 * digQ);
            bDig{idxB} = [al, 0, -al] / (1 + al);
            aDig{idxB} = [1, -2 * cos(w0) / (1 + al), (1 - al) / (1 + al)];
            zDig{idxB} = zeros(2, 1);
        end

        % Bant 6: 1. Derece HPF (Nyquist icinde etkin calismasi icin fc = 4200 Hz)
        fc6 = min(4200, 0.44 * Fs);
        K6  = tan(pi * fc6 / Fs);
        bDig{6} = [1, -1] / (1 + K6);
        aDig{6} = [1, (K6 - 1) / (1 + K6)];
        zDig{6} = zeros(1, 1);
    end

    function vDigChunk = processDigitalEQ(vRawChunk)
        % DC temizle -> 6 paralel IIR filtreden gecir -> topla -> Vref ekle
        [acIn, hpDigState] = filter([1, -1], [1, -0.995], vRawChunk, hpDigState);
        ySum = zeros(size(acIn));
        for idxB = 1:6
            [yk, zDig{idxB}] = filter(bDig{idxB}, aDig{idxB}, acIn, zDig{idxB});
            if digGains(idxB) > 0
                ySum = ySum + digGains(idxB) * yk;
            end
        end
        vDigChunk = VREF_NOMINAL + ySum;
    end

    % =====================================================================
    % NATIVE MATLAB CANLI SES MOTORU (JAVA YOK -> KESIN WINDOWS CIKISI)
    % =====================================================================
    function startAudioEngine()
        if ~strcmp(audioEngineType, 'NONE')
            return;
        end
        hpAudState  = -VREF_NOMINAL;
        prevAudSamp = 0;
        ppBuf       = [];

        if hasADW
            try
                adw = audioDeviceWriter('SampleRate', OUT_FS);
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

        % Hizli vektorel yeniden ornekleme (interp1'den ~50 kat hizli)
        [y44, prevAudSamp] = fastResample(sig, prevAudSamp, Fs, OUT_FS);

        if strcmp(audioEngineType, 'ADW') && ~isempty(adw)
            adw(y44);
        elseif strcmp(audioEngineType, 'PLAYER')
            ppBuf = [ppBuf; y44]; %#ok<AGROW>
            % ~0.28 sn bloklar -> 4 yuvada donusumlu calar (oncekini kesmez!)
            if numel(ppBuf) >= round(OUT_FS * 0.28)
                % Blok kenarlarina 2 ms yumusatma (tikirti onleyici)
                nFade = min(88, floor(numel(ppBuf)/4));
                ramp  = linspace(0, 1, nFade).';
                ppBuf(1:nFade) = ppBuf(1:nFade) .* ramp;
                ppBuf(end-nFade+1:end) = ppBuf(end-nFade+1:end) .* flipud(ramp);

                ppPlayers{ppIdx} = audioplayer(ppBuf, OUT_FS);
                play(ppPlayers{ppIdx});
                ppIdx = mod(ppIdx, numel(ppPlayers)) + 1;
                ppBuf = [];
            end
        end
    end

    % =====================================================================
    % ANA AKIS DONGUSU (HIZLI & GECIKMESIZ)
    % =====================================================================
    function runLoop()
        hannWin    = makeHann(WIN_N);
        winScale   = 2 / sum(hannWin);
        pktTic     = tic;
        pktSamples = 0;
        lastDraw   = tic;
        lastText   = tic;

        try
            while ishandle(fig) && isStreaming
                nAvail = sp.NumBytesAvailable;
                if nAvail > 0
                    newBytes = read(sp, nAvail, 'uint8');
                    rawByteBuf = [rawByteBuf, uint8(newBytes(:).')]; %#ok<AGROW>
                end

                % Kayitta degilken seri tampon birikirse eski baytlari at (kasmayi engeller!)
                if ~isRecording && numel(rawByteBuf) > PKT_BYTES * 6
                    rawByteBuf = rawByteBuf(end - PKT_BYTES * 3 + 1 : end);
                end

                gotPacket = false;
                maxPktPerTick = 4;
                pktDone = 0;

                while numel(rawByteBuf) >= PKT_BYTES && pktDone < maxPktPerTick
                    hdrIdx = find(rawByteBuf(1:end-1) == 255 & rawByteBuf(2:end) == 255, 1, 'first');
                    if isempty(hdrIdx)
                        rawByteBuf = rawByteBuf(end);
                        break;
                    end
                    if hdrIdx > 1
                        rawByteBuf(1:hdrIdx-1) = [];
                    end
                    if numel(rawByteBuf) < PKT_BYTES
                        break;
                    end

                    payload = rawByteBuf(3:PKT_BYTES);
                    rawByteBuf(1:PKT_BYTES) = [];

                    vals = double(typecast(payload, 'uint16'));
                    vRaw = vals(1:2:end).' * (3.3 / 4095);
                    vEq  = vals(2:2:end).' * (3.3 / 4095);
                    vDig = processDigitalEQ(vRaw);

                    bufRaw = [bufRaw(CHUNK+1:end); vRaw];
                    bufEq  = [bufEq(CHUNK+1:end);  vEq];
                    bufDig = [bufDig(CHUNK+1:end); vDig];

                    pktSamples = pktSamples + CHUNK;
                    dtFs = toc(pktTic);
                    if dtFs >= 0.6
                        instFs = pktSamples / dtFs;
                        measuredFs = 0.7 * measuredFs + 0.3 * instFs;
                        pktSamples = 0;
                        pktTic = tic;
                    end

                    if isRecording
                        recRawCells{end+1} = vRaw; %#ok<AGROW>
                        recEqCells{end+1}  = vEq;  %#ok<AGROW>
                        recDigCells{end+1} = vDig; %#ok<AGROW>
                        recSamples = recSamples + CHUNK;
                        if recSamples / Fs >= MAX_REC_SEC
                            onToggleRecord();
                        end
                    end

                    audioMode = get(popAudio, 'Value');
                    if ~isRecording && audioMode > 1
                        if audioMode == 2
                            pushLiveAudio(vEq);
                        elseif audioMode == 3
                            pushLiveAudio(vDig);
                        else
                            pushLiveAudio(vRaw);
                        end
                    elseif ~strcmp(audioEngineType, 'NONE')
                        stopAudioEngine();
                    end

                    gotPacket = true;
                    pktDone = pktDone + 1;
                end

                % Grafikleri ~12 FPS (80 ms), metni ~4 FPS (250 ms) guncelle
                if gotPacket && toc(lastDraw) >= 0.08
                    lastDraw = tic;
                    doText = (toc(lastText) >= 0.25);
                    if doText, lastText = tic; end
                    updatePlots(hannWin, winScale, doText);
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
    end

    % =====================================================================
    % HIZLI GRAFIK VE OLCUM GUNCELLEME
    % =====================================================================
    function updatePlots(hannWin, winScale, doText)
        dcRaw = mean(bufRaw);
        dcEq  = mean(bufEq);
        dcDig = mean(bufDig);
        acRaw = bufRaw - dcRaw;
        acEq  = bufEq  - dcEq;
        acDig = bufDig - dcDig;

        tMs = (0:WIN_N-1).' * (1000 / Fs);
        if get(popView, 'Value') == 1
            set(hRawTime, 'XData', tMs, 'YData', bufRaw);
            set(hEqTime,  'XData', tMs, 'YData', bufEq);
            set(hDigTime, 'XData', tMs, 'YData', bufDig);
            yl = ylim(axTime);
            if yl(1) ~= 0 || yl(2) ~= 3.35
                ylim(axTime, [0 3.35]);
            end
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

        % Tek tarafli kalibreli FFT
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

        % 6-Bant RMS Hesabi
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

        % Metin panelini 4 FPS guncelle (CPU tasarrufu)
        if ~doText
            return;
        end

        if isRecording
            set(btnRecord, 'String', sprintf('Kaydi Durdur (%.1f sn)', recSamples / Fs));
        end

        rmsRaw = sqrt(mean(acRaw.^2));
        rmsEq  = sqrt(mean(acEq.^2));
        rmsDig = sqrt(mean(acDig.^2));

        % Analog vs Dijital spektral benzerlik (0..100%)
        specCorr = sum(PE .* PD) / (norm(PE) * norm(PD) + 1e-9);
        diffRms  = sqrt(mean((acEq - acDig).^2));

        validIdx = find(fAxis >= 25);
        [~, iR] = max(PR(validIdx)); fPeakR = fAxis(validIdx(iR));
        [~, iE] = max(PE(validIdx)); fPeakE = fAxis(validIdx(iE));

        statRaw = checkSignalStatus(bufRaw, dcRaw);
        statEq  = checkSignalStatus(bufEq,  dcEq);

        infoStr = sprintf([ ...
            '=== SISTEM & SES ==================\n' ...
            'Aktif / Olc Fs: %5.0f / %5.0f Hz\n' ...
            'Ses Motoru    : %s\n' ...
            'Dijital Q     : %.2f\n\n' ...
            '--- HAM (GPIO 1) ------------------\n' ...
            'DC: %.2fV | Min/Max: %.2f/%.2fV\n' ...
            'RMS: %.3fV | Tepe: %.0f Hz | %s\n\n' ...
            '--- ANALOG EQ (GPIO 2) ------------\n' ...
            'DC: %.2fV | Min/Max: %.2f/%.2fV\n' ...
            'RMS: %.3fV | Tepe: %.0f Hz | %s\n\n' ...
            '--- ANALOG vs DIJITAL KIYAS -------\n' ...
            'Analog / Ham  : %.2fx\n' ...
            'Dijital / Ham : %.2fx (RMS: %.3fV)\n' ...
            'Spektrum Uyum : %%%.1f\n' ...
            'Fark (RMSE)   : %.3f V'], ...
            Fs, measuredFs, audioStatusStr, digQ, ...
            dcRaw, min(bufRaw), max(bufRaw), rmsRaw, fPeakR, statRaw, ...
            dcEq,  min(bufEq),  max(bufEq),  rmsEq,  fPeakE, statEq, ...
            rmsEq / max(rmsRaw, 1e-4), rmsDig / max(rmsRaw, 1e-4), rmsDig, ...
            specCorr * 100, diffRms);

        set(txtStats, 'String', infoStr);
    end

    % =====================================================================
    % CALLBACK FONKSIYONLARI
    % =====================================================================
    function onTestAudio(~, ~)
        % Windows varsayilan hoparlorunu 440 Hz temiz biple test eder
        try
            tBeep = (0 : round(OUT_FS * 0.35) - 1).' / OUT_FS;
            env   = sin(pi * tBeep / tBeep(end));
            yBeep = 0.35 * sin(2 * pi * 440 * tBeep) .* env;
            testPlayer = audioplayer(yBeep, OUT_FS);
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
        set(hDigTime, 'Visible', vis);
        set(hDigFft,  'Visible', vis);
        set(hBars(3), 'Visible', vis);
    end

    function onRefreshPorts(~, ~)
        items = get(popPort, 'String');
        curSel = items{get(popPort, 'Value')};
        [newList, newIdx] = buildPortList(curSel);
        set(popPort, 'String', newList, 'Value', newIdx);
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
                errordlg(sprintf('Port acilamadi (%s)!\n\n%s', portStr, ME.message), ...
                    'Port Hatasi');
                stopStreaming();
                return;
            end

            rawByteBuf = uint8([]);
            isStreaming = true;
            set(btnStream, 'String', 'Durdur & Kes', 'BackgroundColor', [0.78 0.22 0.22]);
            set(btnRecord, 'Enable', 'on');
            set(popPort, 'Enable', 'off');
            set(btnRefresh, 'Enable', 'off');

            if get(popAudio, 'Value') > 1
                startAudioEngine();
            end

            runLoop();
        else
            stopStreaming();
        end
    end

    function stopStreaming()
        if isRecording
            onToggleRecord();
        end
        isStreaming = false;
        stopAudioEngine();
        if ~isempty(sp)
            try
                write(sp, uint8('X'), 'uint8');
                pause(0.05);
            catch
            end
            try, delete(sp); catch, end
            sp = [];
        end
        if ishandle(fig)
            set(btnStream, 'String', 'Baglan & Baslat', 'BackgroundColor', [0.16 0.62 0.34]);
            set(btnRecord, 'Enable', 'off', 'String', 'Kaydi Baslat', ...
                'BackgroundColor', [0.22 0.45 0.78]);
            set(popPort, 'Enable', 'on');
            set(btnRefresh, 'Enable', 'on');
        end
    end

    function onToggleRecord(~, ~)
        if ~isRecording
            stopAudioEngine();
            recRawCells = {};
            recEqCells  = {};
            recDigCells = {};
            recSamples  = 0;
            isRecording = true;
            set(btnRecord, 'String', 'Kaydi Durdur (0.0 sn)', ...
                'BackgroundColor', [0.85 0.25 0.15]);
        else
            isRecording = false;
            set(btnRecord, 'String', 'Kaydi Baslat', ...
                'BackgroundColor', [0.22 0.45 0.78]);
            if recSamples > 0
                rawAll = vertcat(recRawCells{:});
                eqAll  = vertcat(recEqCells{:});
                digAll = vertcat(recDigCells{:});
                openRecordInspector(rawAll, eqAll, digAll, Fs, centerFreqs, bandNames);
            end
        end
    end

    function onManualFs(~, ~)
        val = str2double(get(edtFs, 'String'));
        if ~isnan(val) && val >= 2000 && val <= 48000
            Fs = round(val);
            set(edtFs, 'String', num2str(Fs));
            xlim(axFft, [0 Fs/2]);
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
            xlim(axFft, [0 Fs/2]);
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
% YARDIMCI FONKSIYONLAR (HIZLI & TOOLBOX'SIZ)
% =========================================================================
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
        portList = {preferPort};
        idx = 1;
    else
        portList = cellstr(p(:));
        idx = find(strcmpi(portList, preferPort), 1);
        if isempty(idx)
            idx = numel(portList);
        end
    end
end

function w = makeHann(n)
    if n <= 1
        w = 1;
    else
        w = 0.5 * (1 - cos(2 * pi * (0:n-1).' / (n - 1)));
    end
end

function edges = getBandEdges(Fs)
    nyq = Fs / 2;
    b5High = min(4200, nyq - 350);
    b6High = min(4950, nyq - 30);
    if b5High <= 2400, b5High = nyq * 0.80; end
    if b6High <= b5High + 50, b6High = nyq - 10; end
    edges = [ ...
        20,     180; ...
        180,    472; ...
        472,    1023; ...
        1023,   2232; ...
        2232,   b5High; ...
        b5High, b6High];
end

function status = checkSignalStatus(v, dc)
    if max(v) >= 3.22
        status = 'UST KIRPMA!';
    elseif min(v) <= 0.08
        status = 'ALT KIRPMA!';
    elseif abs(dc - 1.57) > 0.18
        status = 'DC KAYIK!';
    else
        status = 'TEMIZ';
    end
end

function s = ternaryVis(v)
    if v, s = 'on'; else, s = 'off'; end
end

% =========================================================================
% 3 KANALLI KAYIT INCELEYICI (HAM vs ANALOG EQ vs DIJITAL EQ)
% =========================================================================
function openRecordInspector(rawAll, eqAll, digAll, Fs, centerFreqs, bandNames)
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
    xlabel(axT, 'Zaman (sn) — Buyutecle araliga yaklasip "Secili Araligi Analiz Et" butonuna bas', 'Color', 'w');
    ylabel(axT, 'Voltaj (V)', 'Color', 'w');
    title(axT, sprintf('Kayit Dalga Sekli (%.2f sn | %d ornek/kanal)', durTotal, N), 'Color', 'w');
    xlim(axT, [0 durTotal]); ylim(axT, [0 3.35]);
    legend(axT, {'Ham (GPIO 1)', 'Analog EQ (GPIO 2)', 'Dijital EQ'}, ...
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
    xlim(axF, [0 Fs/2]);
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
        segR = rawAll(i1:i2);
        segE = eqAll(i1:i2);
        segD = digAll(i1:i2);
        L = numel(segR);

        acR = segR - mean(segR);
        acE = segE - mean(segE);
        acD = segD - mean(segD);
        w = makeHann(L);
        sc = 2 / sum(w);

        f  = (0:floor(L/2))' * (Fs / L);
        PR = abs(fft(acR .* w)) * sc; PR = PR(1:numel(f)); PR(1) = 0;
        PE = abs(fft(acE .* w)) * sc; PE = PE(1:numel(f)); PE(1) = 0;
        PD = abs(fft(acD .* w)) * sc; PD = PD(1:numel(f)); PD(1) = 0;

        set(hFftR, 'XData', f, 'YData', PR);
        set(hFftE, 'XData', f, 'YData', PE);
        set(hFftD, 'XData', f, 'YData', PD);
        xlim(axF, [0 Fs/2]);
        ylim(axF, [0 max([0.05, max(PR)*1.15, max(PE)*1.15, max(PD)*1.15])]);
        title(axF, sprintf('FFT Spektrumu (%.2f — %.2f sn | %.2f sn)', ...
            t(i1), t(i2), t(i2)-t(i1)), 'Color', 'w');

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
        rmsR = sqrt(mean(acR.^2));
        rmsE = sqrt(mean(acE.^2));
        rmsD = sqrt(mean(acD.^2));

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
        if mx > 1e-4
            seg = 0.85 * (seg / mx);
        end
        [seg44, ~] = fastResample(seg, 0, Fs, 44100);
        playerObj = audioplayer(seg44, 44100);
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