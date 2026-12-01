function resultado = analizar_disc_ts(opciones)
% ANALIZAR_DISC_TS  Evalua estabilidad (plano Z) y desempeno experimental (E2).
%
% Compara configuraciones de discretizacion (Euler hacia atras vs Tustin) y
% periodos de muestreo (Ts = 20 ms vs 50 ms):
%   1) Estabilidad teorica en plano Z (polos/ceros de T(z) con retardo exacto z^-d,
%      max|z|, margen de ganancia GM, margen de fase PM y ancho de banda f_BW).
%   2) Desempeno experimental en hardware real (media +- DE de N repeticiones:
%      Ts real, RMSE, IAE, |e|_max, t_f, TV_u y saturacion).
% Exporta tabla_e2_disc_ts.tex, resumen_e2_disc_ts.csv, e2_disc_ts_resultado.mat
% y 3 figuras limpias (300 dpi) en CarpetaFiguras.

    arguments
        opciones.CarpetaCsv (1,1) string = ""
        opciones.CarpetaFiguras (1,1) string = ""
        opciones.CarpetaSalida (1,1) string = ""
        opciones.RutaModelo (1,1) string = ""
        opciones.LimpiarFigurasPrevias (1,1) logical = true
        opciones.GuardarFiguras (1,1) logical = true
        opciones.MostrarFiguras (1,1) logical = false
    end

    moduloDir = string(fileparts(mfilename("fullpath")));
    extrasDir = string(fileparts(moduloDir));
    matlabDir = string(fileparts(extrasDir));
    if ~contains(path, char(matlabDir))
        addpath(char(matlabDir));
    end

    if opciones.CarpetaCsv == "", opciones.CarpetaCsv = fullfile(moduloDir, "csv"); end
    if opciones.CarpetaSalida == "", opciones.CarpetaSalida = moduloDir; end
    if opciones.CarpetaFiguras == "", opciones.CarpetaFiguras = fullfile(moduloDir, "graficas"); end

    if ~isfolder(opciones.CarpetaCsv)
        error("e2disc:SinCarpeta", "No existe la carpeta de CSV: %s", opciones.CarpetaCsv);
    end

    reg = cargarRegistro(fullfile(opciones.CarpetaCsv, "registro_e2.json"));
    [Kp, Ki, Kd, Tf, wStopDef] = resolverPidDefault(reg);

    archivos = dir(fullfile(opciones.CarpetaCsv, "*.csv"));
    archivos = archivos(~arrayfun(@(a) contains(lower(a.name), ".partial"), archivos));
    if isempty(archivos)
        error("e2disc:SinDatos", "No se encontraron archivos CSV en: %s", opciones.CarpetaCsv);
    end

    ensayos = struct([]);
    for k = 1:numel(archivos)
        ruta = string(fullfile(archivos(k).folder, archivos(k).name));
        nombreBase = string(erase(archivos(k).name, ".csv"));
        [cond, tsMs, metodo, repIdx] = clasificarArchivo(nombreBase);
        e = leerEnsayoE2(ruta, wStopDef);
        e.Archivo = string(archivos(k).name);
        e.Condicion = cond;
        e.Ts_nom_ms = tsMs;
        e.Metodo = metodo;
        e.Rep = repIdx;
        ensayos = [ensayos; e]; %#ok<AGROW>
    end

    ordenDeseado = ["20ms_EULER", "20ms_TUSTIN", "50ms_EULER", "50ms_TUSTIN"];
    presentes = unique([ensayos.Condicion], "stable");
    condiciones = intersect(ordenDeseado, presentes, "stable");
    resto = setdiff(presentes, condiciones, "stable");
    condiciones = [condiciones(:); sort(resto(:))];

    porEnsayo = tablaPorEnsayo(ensayos);
    [resumen, ensambles] = agregarPorCondicion(ensayos, porEnsayo, condiciones);

    % Analisis teorico en plano Z usando modelo_planta_identificado.mat
    teorico = analizarEstabilidadPlanoZ(resumen, Kp, Ki, Kd, Tf, opciones.RutaModelo, matlabDir);
    if teorico.disponible
        resumen.MaxPoloZ = teorico.maxPoloZ(:);
        resumen.BIBO_Z = teorico.bibo(:);
        resumen.GM_dB = teorico.Gm_dB(:);
        resumen.PM_deg = teorico.Pm_deg(:);
        resumen.fBW_Hz = teorico.fBW_Hz(:);
        resumen.fs_sobre_fBW = teorico.fsRatio(:);
    else
        K = height(resumen);
        resumen.MaxPoloZ = nan(K, 1);
        resumen.BIBO_Z = false(K, 1);
        resumen.GM_dB = nan(K, 1);
        resumen.PM_deg = nan(K, 1);
        resumen.fBW_Hz = nan(K, 1);
        resumen.fs_sobre_fBW = nan(K, 1);
    end

    imprimirResumenConsola(resumen, Kp, Ki, Kd, Tf);

    if ~isfolder(opciones.CarpetaSalida), mkdir(opciones.CarpetaSalida); end
    exportarTablaLatex(resumen, fullfile(opciones.CarpetaSalida, "tabla_e2_disc_ts.tex"));
    writetable(resumen, fullfile(opciones.CarpetaSalida, "resumen_e2_disc_ts.csv"));

    resultado = struct("condiciones", condiciones, "porEnsayo", porEnsayo, ...
        "resumen", resumen, "ensambles", ensambles, "ensayos", ensayos, ...
        "teorico", teorico);
    save(fullfile(opciones.CarpetaSalida, "e2_disc_ts_resultado.mat"), ...
        "resultado", "resumen", "porEnsayo", "ensambles", "teorico");

    if opciones.GuardarFiguras || opciones.MostrarFiguras
        if opciones.GuardarFiguras
            if ~isfolder(opciones.CarpetaFiguras)
                mkdir(opciones.CarpetaFiguras);
            elseif opciones.LimpiarFigurasPrevias
                viejas = dir(fullfile(opciones.CarpetaFiguras, "*.png"));
                for i = 1:numel(viejas)
                    delete(fullfile(viejas(i).folder, viejas(i).name));
                end
            end
        end
        vis = "off";
        if opciones.MostrarFiguras, vis = "on"; end

        if teorico.disponible
            exportarFig1PlanoZ(teorico, resumen, opciones.CarpetaFiguras, opciones.GuardarFiguras, vis);
        end
        exportarFig2Experimental(ensayos, ensambles, resumen, opciones.CarpetaFiguras, opciones.GuardarFiguras, vis);
        exportarFig3Metricas(resumen, opciones.CarpetaFiguras, opciones.GuardarFiguras, vis);
    end
end

%% ========================================================================
%  LECTURA Y VALIDACION DE CSVs
%  ========================================================================
function e = leerEnsayoE2(ruta, wStopDef)
    T = frenado.leerCSV(ruta);
    if ~ismember("ctrl_mode", string(T.Properties.VariableNames))
        error("e2disc:Formato", "Se requiere formato runpid (15 cols): %s", ruta);
    end

    meta = regexprep(ruta, '\.csv$', '.capture.json', 'ignorecase');
    paradaConfirmada = false;
    if isfile(meta)
        cap = jsondecode(fileread(meta));
        validos = ["parada_detectada", "duracion_maxima", "w_final_alcanzada"];
        if ~isfield(cap, "status") || string(cap.status) ~= "complete" || ...
           ~isfield(cap, "rows") || cap.rows ~= height(T) || ...
           ~isfield(cap, "result") || ~ismember(string(cap.result), validos)
            error("e2disc:CapturaIncompleta", "Captura invalida: %s", ruta);
        end
        paradaConfirmada = ismember(string(cap.result), ["parada_detectada", "w_final_alcanzada"]);
    end

    post = upper(strip(string(T.phase))) ~= "PRE";
    t_ms = T.t_ms(post);
    t = (t_ms - t_ms(1)) / 1000.0;
    w = T.w_meas(post);
    r = T.w_ref(post);
    u = T.u_brake(post);
    flags = uint32(T.flags(post));

    wStop = wStopDef;
    if ~isfinite(wStop), wStop = min(r); end
    idxParada = find(w <= wStop, 1);
    tf = NaN;
    if ~isempty(idxParada)
        if idxParada >= 2
            frac = min(max((w(idxParada-1) - wStop) / max(w(idxParada-1) - w(idxParada), eps), 0), 1);
            tf = t(idxParada-1) + frac * (t(idxParada) - t(idxParada-1));
            rango = 1:idxParada;
            t = t(rango); w = w(rango); r = r(rango); u = u(rango); flags = flags(rango);
        else
            tf = t(1);
        end
    elseif paradaConfirmada
        tf = t(end);
    end

    err = w - r;
    dt = diff(t);
    dtPos = max(dt, 1e-6);
    dur = max(t(end), 1e-6);
    sat = (u(1:end-1) <= 1e-6) | (u(1:end-1) >= 1 - 1e-6);
    aw = bitand(flags, uint32(16)) ~= 0;

    e = struct( ...
        "t", t(:), "w", w(:), "r", r(:), "err", err(:), "u", u(:), "flags", flags(:), ...
        "W0", w(1), "Ts_real_ms", median(dt) * 1000.0, "Tiempo_s", tf, ...
        "IAE", trapz(t, abs(err)), ...
        "RMSE", sqrt(mean(err.^2)), ...
        "ErrorMax", max(abs(err)), ...
        "Variacion_u", sum(abs(diff(u))), ...
        "Saturacion_pct", 100.0 * sum(dt(sat)) / dur, ...
        "AntiWindup_pct", 100.0 * mean(double(aw)), ...
        "PicoAlpha", max(abs(diff(w) ./ dtPos)));
end

function [cond, tsMs, metodo, repIdx] = clasificarArchivo(nombreBase)
    s = upper(char(nombreBase));
    tokRep = regexp(s, '_REP(\d+)$', 'tokens', 'once');
    repIdx = 1;
    if ~isempty(tokRep), repIdx = str2double(tokRep{1}); end
    tokTs = regexp(s, '(\d+)MS', 'tokens', 'once');
    if isempty(tokTs)
        error("e2disc:Nombre", "No se detecto periodo <N>ms en: %s", nombreBase);
    end
    tsMs = str2double(tokTs{1});
    if contains(s, "TUSTIN")
        metodo = "TUSTIN";
    elseif contains(s, "EULER")
        metodo = "EULER";
    else
        error("e2disc:Nombre", "No se detecto EULER o TUSTIN en: %s", nombreBase);
    end
    cond = string(sprintf("%dms_%s", round(tsMs), metodo));
end

function reg = cargarRegistro(ruta)
    reg = struct();
    if isfile(ruta)
        try reg = jsondecode(fileread(ruta)); catch; end
    end
end

function [Kp, Ki, Kd, Tf, wStop] = resolverPidDefault(reg)
    Kp = 0.03540; Ki = 0.02500; Kd = 0.00060; Tf = 0.1000; wStop = 5.0;
    if isstruct(reg)
        if isfield(reg, "kp"), Kp = double(reg.kp); end
        if isfield(reg, "ki"), Ki = double(reg.ki); end
        if isfield(reg, "kd"), Kd = double(reg.kd); end
        if isfield(reg, "tf"), Tf = double(reg.tf); end
        if isfield(reg, "w_stop"), wStop = double(reg.w_stop); end
    end
end

%% ========================================================================
%  ANALISIS TEORICO DE ESTABILIDAD EN PLANO Z
%  ========================================================================
function teo = analizarEstabilidadPlanoZ(resumen, Kp, Ki, Kd, Tf, rutaModeloOpt, matlabDir)
    teo = struct("disponible", false);
    rutaModelo = "";
    if strlength(strtrim(rutaModeloOpt)) > 0 && isfile(rutaModeloOpt)
        rutaModelo = rutaModeloOpt;
    else
        def = fullfile(matlabDir, "caracterizacion_parametros", "modelo_planta_identificado.mat");
        if isfile(def), rutaModelo = def; end
    end
    if rutaModelo == "", return; end

    M = load(rutaModelo);
    a = double(M.a); Kb_J = double(M.Kb_J); L = double(M.L);

    s = tf("s");
    [nP, dP] = pade(L, 1);
    Ps_pade = (Kb_J / (s + a)) * tf(nP, dP);
    Cs = minreal(tf(Kp, 1) + tf(Ki, [1, 0]) + tf([Kd, 0], [Tf, 1]), 1e-8);
    Ts_cont = minreal(feedback(Cs * Ps_pade, 1), 1e-8);

    K = height(resumen);
    items = struct([]);
    maxPoloZ = nan(K, 1); bibo = false(K, 1);
    Gm_dB = nan(K, 1); Pm_deg = nan(K, 1);
    fBW_Hz = nan(K, 1); fsRatio = nan(K, 1);

    for k = 1:K
        Ts = resumen.Ts_nom_ms(k) / 1000.0;
        metodo = resumen.Metodo(k);
        d = max(0, round(L / Ts));
        z = tf("z", Ts);

        % Planta discreta ZOH con retardo exacto z^-d
        Gz = c2d(tf(Kb_J, [1, a]), Ts, "zoh") * (z^(-d));

        % Controlador discreto exacto segun metodo
        if metodo == "TUSTIN"
            Ci = tf([0.5 * Ki * Ts, 0.5 * Ki * Ts], [1, -1], Ts);
            Cd = tf([2 * Kd, -2 * Kd], [2 * Tf + Ts, -(2 * Tf - Ts)], Ts);
        else
            Ci = tf([Ki * Ts, 0], [1, -1], Ts);
            Cd = tf([Kd, -Kd], [Tf + Ts, -Tf], Ts);
        end
        Cz = minreal(tf(Kp, 1, Ts) + Ci + Cd, 1e-8);
        Lz = Cz * Gz;
        Tz = feedback(Lz, 1);

        pZ = pole(Tz);
        zZ = zero(Tz);
        maxPoloZ(k) = max(abs(pZ));
        bibo(k) = maxPoloZ(k) < 1.0;

        [gm, pm] = margin(Lz);
        Gm_dB(k) = 20 * log10(gm);
        Pm_deg(k) = pm;

        bw = bandwidth(Tz);
        if isfinite(bw) && bw > 0
            fBW_Hz(k) = bw / (2 * pi);
            fsRatio(k) = (1.0 / Ts) / fBW_Hz(k);
        end

        it = struct("Condicion", resumen.Condicion(k), "Ts", Ts, "d", d, ...
            "Metodo", metodo, "Cz", Cz, "Gz", Gz, "Tz", Tz, ...
            "polosZ", pZ, "cerosZ", zZ, "maxPoloZ", maxPoloZ(k), ...
            "bibo", bibo(k), "Gm_dB", Gm_dB(k), "Pm_deg", Pm_deg(k), ...
            "fBW_Hz", fBW_Hz(k), "fsRatio", fsRatio(k));
        items = [items; it]; %#ok<AGROW>
    end

    teo = struct("disponible", true, "Ts_cont", Ts_cont, "items", items, ...
        "maxPoloZ", maxPoloZ, "bibo", bibo, "Gm_dB", Gm_dB, "Pm_deg", Pm_deg, ...
        "fBW_Hz", fBW_Hz, "fsRatio", fsRatio);
end

%% ========================================================================
%  TABLAS Y PROMEDIADO DE ENSAMBLE
%  ========================================================================
function T = tablaPorEnsayo(ensayos)
    T = table( ...
        [ensayos.Condicion].', [ensayos.Ts_nom_ms].', [ensayos.Metodo].', ...
        [ensayos.Rep].', [ensayos.Archivo].', [ensayos.Ts_real_ms].', ...
        [ensayos.W0].', [ensayos.RMSE].', [ensayos.IAE].', [ensayos.ErrorMax].', ...
        [ensayos.Tiempo_s].', [ensayos.Variacion_u].', [ensayos.Saturacion_pct].', ...
        [ensayos.AntiWindup_pct].', [ensayos.PicoAlpha].', ...
        VariableNames=[ ...
            "Condicion", "Ts_nom_ms", "Metodo", "Rep", "Archivo", "Ts_real_ms", ...
            "W0", "RMSE", "IAE", "ErrorMax", "Tiempo_s", "Variacion_u", ...
            "Saturacion_pct", "AntiWindup_pct", "PicoAlpha"]);
end

function [resumen, ensambles] = agregarPorCondicion(ensayos, porEnsayo, condiciones)
    K = numel(condiciones);
    metricas = ["Ts_real_ms", "W0", "RMSE", "IAE", "ErrorMax", "Tiempo_s", ...
                "Variacion_u", "Saturacion_pct", "AntiWindup_pct", "PicoAlpha"];
    tsNom = zeros(K, 1); metVec = strings(K, 1); N_vec = zeros(K, 1);
    medias = nan(K, numel(metricas)); desvs = nan(K, numel(metricas));
    ensambles = struct([]);

    for k = 1:K
        cond = condiciones(k);
        mask = porEnsayo.Condicion == cond;
        subE = ensayos(mask); subT = porEnsayo(mask, :);
        tsNom(k) = subE(1).Ts_nom_ms;
        metVec(k) = subE(1).Metodo;
        N_vec(k) = numel(subE);
        for m = 1:numel(metricas)
            vals = subT.(metricas(m));
            medias(k, m) = mean(vals, "omitnan");
            if nnz(isfinite(vals)) > 1, desvs(k, m) = std(vals, "omitnan"); end
        end

        tMin = min(arrayfun(@(s) s.t(end), subE));
        tsGrid = tsNom(k) / 1000.0;
        tComun = (0:tsGrid:tMin).';
        if numel(tComun) < 2, tComun = linspace(0, max(tMin, tsGrid), 10).'; end
        nPts = numel(tComun); nRep = numel(subE);
        W = zeros(nPts, nRep); R = zeros(nPts, nRep); E = zeros(nPts, nRep);
        U = zeros(nPts, nRep); IAE_ac = zeros(nPts, nRep);
        for j = 1:nRep
            W(:, j) = interp1(subE(j).t, subE(j).w, tComun, "linear", "extrap");
            R(:, j) = interp1(subE(j).t, subE(j).r, tComun, "linear", "extrap");
            E(:, j) = W(:, j) - R(:, j);
            U(:, j) = interp1(subE(j).t, subE(j).u, tComun, "previous", "extrap");
            IAE_ac(:, j) = cumtrapz(tComun, abs(E(:, j)));
        end
        ens = struct("Condicion", cond, "Ts_nom_ms", tsNom(k), "Metodo", metVec(k), ...
            "N", nRep, "t", tComun, ...
            "w_mean", mean(W, 2), "w_std", stdSeguro(W), ...
            "r_mean", mean(R, 2), ...
            "e_mean", mean(E, 2), "e_std", stdSeguro(E), ...
            "u_mean", mean(U, 2), ...
            "iae_mean", mean(IAE_ac, 2), "iae_std", stdSeguro(IAE_ac));
        ensambles = [ensambles; ens]; %#ok<AGROW>
    end

    resumen = table(condiciones(:), tsNom, metVec, N_vec, ...
        VariableNames=["Condicion", "Ts_nom_ms", "Metodo", "N"]);
    for m = 1:numel(metricas)
        resumen.(metricas(m) + "_media") = medias(:, m);
        resumen.(metricas(m) + "_de") = desvs(:, m);
    end
end

function s = stdSeguro(M)
    if size(M, 2) <= 1, s = zeros(size(M, 1), 1); else, s = std(M, 0, 2); end
end

function imprimirResumenConsola(resumen, Kp, Ki, Kd, Tf)
    fprintf("\n==========================================================================================\n");
    fprintf("  PUNTO EXTRA E2 — DISCRETIZACION Y PERIODO DE MUESTREO (Kp=%.5f Ki=%.5f Kd=%.5f Tf=%.3f)\n", Kp, Ki, Kd, Tf);
    fprintf("==========================================================================================\n");
    fprintf("%-12s %2s | %6s %6s %6s %5s | %10s %10s %6s %6s %6s %5s\n", ...
        "Condicion", "N", "max|z|", "GM(dB)", "PM(dg)", "fs/BW", "RMSE", "IAE", "|e|max", "TV_u", "Sat%", "tf(s)");
    fprintf("%s\n", repmat('-', 1, 108));
    for k = 1:height(resumen)
        fprintf("%-12s %2d | %6.4f %6.2f %6.1f %5.1f | %4.2f+-%4.2f %4.2f+-%4.2f %6.2f %6.2f %5.1f%% %5.2f\n", ...
            resumen.Condicion(k), resumen.N(k), ...
            resumen.MaxPoloZ(k), resumen.GM_dB(k), resumen.PM_deg(k), resumen.fs_sobre_fBW(k), ...
            resumen.RMSE_media(k), fillmissing(resumen.RMSE_de(k), "constant", 0), ...
            resumen.IAE_media(k), fillmissing(resumen.IAE_de(k), "constant", 0), ...
            resumen.ErrorMax_media(k), resumen.Variacion_u_media(k), ...
            resumen.Saturacion_pct_media(k), resumen.Tiempo_s_media(k));
    end
    fprintf("%s\n\n", repmat('-', 1, 108));
end

function exportarTablaLatex(T, ruta)
    [fid, msg] = fopen(ruta, "w");
    if fid < 0, error("e2disc:Escritura", "%s: %s", ruta, msg); end
    cierre = onCleanup(@() fclose(fid));
    cols = ["RMSE", "IAE", "ErrorMax", "Tiempo_s", "Variacion_u", "Saturacion_pct"];
    fprintf(fid, "%% Extra E2: Estabilidad teorica (plano Z) y desempeno experimental.\n");
    fprintf(fid, "\\begin{tabular}{lrrrrrrrrrr}\n\\hline\n");
    fprintf(fid, "Condici\\'on & $n$ & $\\max|z|$ & GM [dB] & PM [$^\\circ$] & RMSE & IAE & $|e|_{\\max}$ & $t_f$ [s] & $\\sum|\\Delta u|$ & Sat. [\\%%] \\\\\n\\hline\n");
    for k = 1:height(T)
        fprintf(fid, "%s & %d & %.4f & %.1f & %.1f", ...
            strrep(char(T.Condicion(k)), "_", "\\_"), T.N(k), ...
            T.MaxPoloZ(k), T.GM_dB(k), T.PM_deg(k));
        for c = cols
            m = T.(c + "_media")(k); d = T.(c + "_de")(k);
            if ~isfinite(m), fprintf(fid, " & --");
            elseif ~isfinite(d), fprintf(fid, " & %.3g", m);
            else, fprintf(fid, " & $%.3g \\pm %.3g$", m, d); end
        end
        fprintf(fid, " \\\\\n");
    end
    fprintf(fid, "\\hline\n\\end{tabular}\n");
end

%% ========================================================================
%  FIGURAS LIMPIAS (TEMA CLARO, 300 DPI)
%  ========================================================================
function fig = crearFiguraClara(posicion, vis)
    fig = figure(Visible=vis, Color="w", Position=posicion);
    try theme(fig, "light"); catch; end
end

function c = colorE2(cond)
    switch char(cond)
        case "20ms_EULER",  c = [0.00, 0.45, 0.74]; % azul
        case "20ms_TUSTIN", c = [0.13, 0.58, 0.25]; % verde
        case "50ms_EULER",  c = [0.85, 0.33, 0.10]; % naranja
        case "50ms_TUSTIN", c = [0.58, 0.40, 0.74]; % morado
        otherwise,          c = [0.35, 0.35, 0.35];
    end
end

function exportarFig1PlanoZ(teo, resumen, carpetaFig, guardar, vis)
    K = numel(teo.items);
    fig = crearFiguraClara([80 60 max(960, 380 * K) 740], vis);
    if guardar && vis == "off", cierre = onCleanup(@() close(fig)); end
    tl = tiledlayout(fig, 2, K, TileSpacing="compact", Padding="compact");
    th = linspace(0, 2*pi, 300);

    for k = 1:K
        it = teo.items(k);
        c = colorE2(it.Condicion);
        ax = nexttile(tl, k); hold(ax, "on"); grid(ax, "on"); axis(ax, "equal");
        fill(ax, [-1.25 1.25 1.25 -1.25], [-1.25 -1.25 1.25 1.25], [0.90 0.97 0.92], EdgeColor="none", HandleVisibility="off");
        fill(ax, it.maxPoloZ*cos(th), it.maxPoloZ*sin(th), [1 1 1], EdgeColor=[0.2 0.6 0.3], LineStyle="--", LineWidth=1.0, HandleVisibility="off");
        plot(ax, cos(th), sin(th), "k-", LineWidth=1.3, DisplayName="|z| = 1");
        plot(ax, real(it.polosZ), imag(it.polosZ), "rx", MarkerSize=8, LineWidth=1.8, DisplayName=sprintf("Polos (max=%.4f)", it.maxPoloZ));
        if ~isempty(it.cerosZ)
            plot(ax, real(it.cerosZ), imag(it.cerosZ), "o", Color=c, MarkerSize=7, LineWidth=1.5, DisplayName="Ceros");
        end
        xlim(ax, [-1.15 1.15]); ylim(ax, [-1.15 1.15]);
        xlabel(ax, "Re\{z\}"); ylabel(ax, "Im\{z\}");
        nom = strrep(char(it.Condicion), "_", " ");
        title(ax, sprintf("%s (d=%d)\nGM=%.1f dB | PM=%.1f°", nom, it.d, it.Gm_dB, it.Pm_deg), Interpreter="none");
        legend(ax, Location="southwest", FontSize=8);
    end

    % Fila inferior completa: escalon lineal continuo vs discretos
    axStep = nexttile(tl, K + 1, [1, K]); hold(axStep, "on"); grid(axStep, "on");
    tCont = linspace(0, 4.0, 400);
    yCont = step(teo.Ts_cont, tCont);
    plot(axStep, tCont, yCont, "k--", LineWidth=1.6, DisplayName="T(s) continuo (Pade 1)");
    for k = 1:K
        it = teo.items(k);
        c = colorE2(it.Condicion);
        tZ = (0:it.Ts:4.0).';
        yZ = step(it.Tz, tZ);
        lbl = sprintf("%s (max|z|=%.4f, PM=%.1f°, fs/fBW=%.1f)", ...
            strrep(char(it.Condicion), "_", " "), it.maxPoloZ, it.Pm_deg, it.fsRatio);
        stairs(axStep, tZ, yZ, "-", Color=c, LineWidth=1.9, DisplayName=lbl);
    end
    yline(axStep, 1.0, "k:", HandleVisibility="off");
    xlabel(axStep, "Tiempo (s)"); ylabel(axStep, "Respuesta al escalon normalizada");
    title(axStep, "Comparacion teorica en lazo cerrado: continuo vs discretizaciones / Ts");
    legend(axStep, Location="southeast", Interpreter="none");

    title(tl, "PUNTO EXTRA E2 — ESTABILIDAD EN PLANO Z: EULER vs TUSTIN Y Ts = 20 ms vs 50 ms", FontWeight="bold", FontSize=13);
    if guardar
        exportgraphics(fig, fullfile(carpetaFig, "fig1_estabilidad_plano_z_e2.png"), Resolution=300);
    end
end

function exportarFig2Experimental(ensayos, ensambles, resumen, carpetaFig, guardar, vis)
    fig = crearFiguraClara([80 60 1180 760], vis);
    if guardar && vis == "off", cierre = onCleanup(@() close(fig)); end
    tl = tiledlayout(fig, 2, 2, TileSpacing="compact", Padding="compact");

    % 1) Velocidad vs referencia
    ax1 = nexttile(tl); hold(ax1, "on"); grid(ax1, "on");
    for k = 1:numel(ensambles)
        ens = ensambles(k); c = colorE2(ens.Condicion);
        sub = ensayos([ensayos.Condicion] == ens.Condicion);
        for j = 1:numel(sub)
            plot(ax1, sub(j).t, sub(j).w, "-", Color=[c, 0.25], LineWidth=0.9, HandleVisibility="off");
        end
        plot(ax1, ens.t, ens.w_mean, "-", Color=c, LineWidth=2.2, ...
            DisplayName=sprintf("%s (t_f=%.2f s)", strrep(char(ens.Condicion), "_", " "), resumen.Tiempo_s_media(k)));
    end
    plot(ax1, ensambles(1).t, ensambles(1).r_mean, "k--", LineWidth=1.4, DisplayName="Referencia \omega_{ref}");
    xlabel(ax1, "Tiempo desde corte (s)"); ylabel(ax1, "Velocidad angular \omega (rad/s)");
    title(ax1, "Seguimiento experimental (promedio de ensamble)");
    legend(ax1, Location="northeast");

    % 2) Error con banda +-1 sigma
    ax2 = nexttile(tl); hold(ax2, "on"); grid(ax2, "on");
    yline(ax2, 0, "k:", LineWidth=1.1, HandleVisibility="off");
    for k = 1:numel(ensambles)
        ens = ensambles(k); c = colorE2(ens.Condicion);
        if ens.N >= 2
            fill(ax2, [ens.t; flipud(ens.t)], ...
                [ens.e_mean + ens.e_std; flipud(ens.e_mean - ens.e_std)], ...
                c, FaceAlpha=0.14, EdgeColor="none", HandleVisibility="off");
        end
        plot(ax2, ens.t, ens.e_mean, "-", Color=c, LineWidth=2.0, ...
            DisplayName=sprintf("%s (RMSE=%.2f)", strrep(char(ens.Condicion), "_", " "), resumen.RMSE_media(k)));
    end
    xlabel(ax2, "Tiempo desde corte (s)"); ylabel(ax2, "Error e(t) = \omega - \omega_{ref} (rad/s)");
    title(ax2, "Error de seguimiento (banda \pm1\sigma)");
    legend(ax2, Location="best", Interpreter="none");

    % 3) Senal de control u(t)
    ax3 = nexttile(tl); hold(ax3, "on"); grid(ax3, "on");
    for k = 1:numel(ensambles)
        ens = ensambles(k); c = colorE2(ens.Condicion);
        stairs(ax3, ens.t, ens.u_mean, "-", Color=c, LineWidth=2.0, ...
            DisplayName=sprintf("%s (TV_u=%.2f, Sat=%.0f%%)", strrep(char(ens.Condicion), "_", " "), ...
                resumen.Variacion_u_media(k), resumen.Saturacion_pct_media(k)));
    end
    ylim(ax3, [-0.05, 1.05]); yline(ax3, [0 1], "k:", HandleVisibility="off");
    xlabel(ax3, "Tiempo desde corte (s)"); ylabel(ax3, "Accion de freno u(t) [0..1]");
    title(ax3, "Resolucion temporal de la accion de control u(t)");
    legend(ax3, Location="northeast", Interpreter="none");

    % 4) IAE acumulado
    ax4 = nexttile(tl); hold(ax4, "on"); grid(ax4, "on");
    for k = 1:numel(ensambles)
        ens = ensambles(k); c = colorE2(ens.Condicion);
        if ens.N >= 2
            fill(ax4, [ens.t; flipud(ens.t)], ...
                [ens.iae_mean + ens.iae_std; flipud(ens.iae_mean - ens.iae_std)], ...
                c, FaceAlpha=0.14, EdgeColor="none", HandleVisibility="off");
        end
        plot(ax4, ens.t, ens.iae_mean, "-", Color=c, LineWidth=2.0, ...
            DisplayName=sprintf("%s (IAE=%.2f rad)", strrep(char(ens.Condicion), "_", " "), resumen.IAE_media(k)));
    end
    xlabel(ax4, "Tiempo desde corte (s)"); ylabel(ax4, "IAE acumulado (rad)");
    title(ax4, "Error absoluto integrado acumulado (IAE)");
    legend(ax4, Location="northwest", Interpreter="none");

    title(tl, "PUNTO EXTRA E2 — DESEMPENO EXPERIMENTAL: DISCRETIZACIONES Y Ts", FontWeight="bold", FontSize=13);
    if guardar
        exportgraphics(fig, fullfile(carpetaFig, "fig2_desempeno_experimental_e2.png"), Resolution=300);
    end
end

function exportarFig3Metricas(resumen, carpetaFig, guardar, vis)
    fig = crearFiguraClara([100 80 1240 720], vis);
    if guardar && vis == "off", cierre = onCleanup(@() close(fig)); end
    tl = tiledlayout(fig, 2, 3, TileSpacing="compact", Padding="compact");
    K = height(resumen);
    etiquetasX = arrayfun(@(s) strrep(char(s), "_", " "), resumen.Condicion, UniformOutput=false);

    specs = { ...
        "RMSE_media",           "RMSE_de",           "RMSE (rad/s)",               "Error RMSE (experimental)",      "%.2f"; ...
        "IAE_media",            "IAE_de",            "IAE (rad)",                  "Error acumulado IAE",            "%.2f"; ...
        "ErrorMax_media",       "ErrorMax_de",       "Error pico |e|_{max} (rad/s)","Desviacion maxima |e|_{max}",   "%.2f"; ...
        "Variacion_u_media",    "Variacion_u_de",    "Variacion \Sigma|\Delta u|", "Suavidad del servo TV_u",        "%.2f"; ...
        "PM_deg",               "",                  "Margen de fase PM (deg)",    "Estabilidad teorica (PM)",       "%.1f°"; ...
        "Tiempo_s_media",       "Tiempo_s_de",       "Tiempo hasta w_{stop} (s)",  "Duracion de frenado t_f",        "%.2f s" ...
    };

    for s = 1:size(specs, 1)
        ax = nexttile(tl); hold(ax, "on"); grid(ax, "on");
        y = resumen.(specs{s, 1});
        if strlength(specs{s, 2}) > 0
            e = resumen.(specs{s, 2});
        else
            e = zeros(K, 1);
        end
        b = bar(ax, 1:K, y, FaceColor="flat", BarWidth=0.55);
        for k = 1:K, b.CData(k, :) = colorE2(resumen.Condicion(k)); end
        validE = isfinite(e) & (e > 0);
        if any(validE), errorbar(ax, find(validE), y(validE), e(validE), "k.", LineWidth=1.3, CapSize=6); end
        yMax = max(y + max(0, fillmissing(e, "constant", 0)));
        if ~isfinite(yMax) || yMax <= 0, yMax = 1; end
        ylim(ax, [0, yMax * 1.25]);
        for k = 1:K
            if isfinite(y(k))
                yTop = y(k) + max(0, fillmissing(e(k), "constant", 0));
                text(ax, k, yTop + 0.04 * yMax, sprintf(specs{s, 5}, y(k)), ...
                    HorizontalAlignment="center", VerticalAlignment="bottom", FontSize=9.5, FontWeight="bold");
            end
        end
        xticks(ax, 1:K); xticklabels(ax, etiquetasX); ax.TickLabelInterpreter = "none";
        ax.XAxis.FontSize = 8.5; xtickangle(ax, 12);
        ylabel(ax, specs{s, 3}); title(ax, specs{s, 4});
    end

    title(tl, "PUNTO EXTRA E2 — METRICAS DE ESTABILIDAD Y DESEMPENO (MEDIA \pm 1\sigma)", FontWeight="bold", FontSize=12.5);
    if guardar
        exportgraphics(fig, fullfile(carpetaFig, "fig3_metricas_e2.png"), Resolution=300);
    end
end
