function resultado = analizar_gs(opciones)
% ANALIZAR_GS  Evalua PID fijo (GS_OFF) vs Gain Scheduling (GS_ON) — Extra E3.
%
% Calcula metricas globales y separadas por region de velocidad (alta vs baja
% w <= w_th), verifica transferencia suave (bumpless) en los terminos P/I/D,
% exporta tabla_e3_gs.tex, resumen_e3_gs.csv, e3_gs_resultado.mat y 3 figuras (300 dpi).

    arguments
        opciones.CarpetaCsv (1,1) string = ""
        opciones.CarpetaFiguras (1,1) string = ""
        opciones.CarpetaSalida (1,1) string = ""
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
        error("e3gs:SinCarpeta", "No existe la carpeta de CSV: %s", opciones.CarpetaCsv);
    end

    reg = cargarRegistro(fullfile(opciones.CarpetaCsv, "registro_e3.json"));
    wTh = 18.0; wStopDef = 5.0;
    if isstruct(reg)
        if isfield(reg, "w_th"), wTh = double(reg.w_th); end
        if isfield(reg, "w_stop"), wStopDef = double(reg.w_stop); end
    end

    archivos = dir(fullfile(opciones.CarpetaCsv, "*.csv"));
    archivos = archivos(~arrayfun(@(a) contains(lower(a.name), ".partial"), archivos));
    if isempty(archivos)
        error("e3gs:SinDatos", "No se encontraron archivos CSV en: %s", opciones.CarpetaCsv);
    end

    ensayos = struct([]);
    for k = 1:numel(archivos)
        ruta = string(fullfile(archivos(k).folder, archivos(k).name));
        nombreBase = string(erase(archivos(k).name, ".csv"));
        [cond, repIdx] = clasificarArchivo(nombreBase);
        e = leerEnsayoGs(ruta, wTh, wStopDef);
        e.Archivo = string(archivos(k).name);
        e.Condicion = cond;
        e.Rep = repIdx;
        ensayos = [ensayos; e]; %#ok<AGROW>
    end

    ordenDeseado = ["GS_OFF", "GS_ON"];
    presentes = unique([ensayos.Condicion], "stable");
    condiciones = intersect(ordenDeseado, presentes, "stable");
    resto = setdiff(presentes, condiciones, "stable");
    condiciones = [condiciones(:); sort(resto(:))];

    porEnsayo = tablaPorEnsayo(ensayos);
    [resumen, ensambles] = agregarPorCondicion(ensayos, porEnsayo, condiciones);

    imprimirResumenConsola(resumen, wTh);

    if ~isfolder(opciones.CarpetaSalida), mkdir(opciones.CarpetaSalida); end
    exportarTablaLatex(resumen, fullfile(opciones.CarpetaSalida, "tabla_e3_gs.tex"));
    writetable(resumen, fullfile(opciones.CarpetaSalida, "resumen_e3_gs.csv"));

    resultado = struct("condiciones", condiciones, "porEnsayo", porEnsayo, ...
        "resumen", resumen, "ensambles", ensambles, "ensayos", ensayos, "wTh", wTh);
    save(fullfile(opciones.CarpetaSalida, "e3_gs_resultado.mat"), ...
        "resultado", "resumen", "porEnsayo", "ensambles");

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

        exportarFig1Comparacion(ensayos, ensambles, resumen, wTh, opciones.CarpetaFiguras, opciones.GuardarFiguras, vis);
        exportarFig2Metricas(resumen, wTh, opciones.CarpetaFiguras, opciones.GuardarFiguras, vis);
        exportarFig3Componentes(ensambles, resumen, wTh, opciones.CarpetaFiguras, opciones.GuardarFiguras, vis);
    end
end

function e = leerEnsayoGs(ruta, wTh, wStopDef)
    T = frenado.leerCSV(ruta);
    if ~ismember("ctrl_mode", string(T.Properties.VariableNames))
        error("e3gs:Formato", "Se requiere formato runpid (15 cols): %s", ruta);
    end

    meta = regexprep(ruta, '\.csv$', '.capture.json', 'ignorecase');
    paradaConfirmada = false;
    if isfile(meta)
        cap = jsondecode(fileread(meta));
        validos = ["parada_detectada", "duracion_maxima", "w_final_alcanzada"];
        if ~isfield(cap, "status") || string(cap.status) ~= "complete" || ...
           ~isfield(cap, "rows") || cap.rows ~= height(T) || ...
           ~isfield(cap, "result") || ~ismember(string(cap.result), validos)
            error("e3gs:CapturaIncompleta", "Captura invalida: %s", ruta);
        end
        paradaConfirmada = ismember(string(cap.result), ["parada_detectada", "w_final_alcanzada"]);
    end

    post = upper(strip(string(T.phase))) ~= "PRE";
    t_ms = T.t_ms(post);
    t = (t_ms - t_ms(1)) / 1000.0;
    w = T.w_meas(post);
    r = T.w_ref(post);
    u = T.u_brake(post);
    pT = T.p_term(post); iT = T.i_term(post); dT = T.d_term(post);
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
            t = t(rango); w = w(rango); r = r(rango); u = u(rango);
            pT = pT(rango); iT = iT(rango); dT = dT(rango); flags = flags(rango);
        else
            tf = t(1);
        end
    elseif paradaConfirmada
        tf = t(end);
    end

    err = w - r;
    dt = diff(t);
    dur = max(t(end), 1e-6);
    sat = (u(1:end-1) <= 1e-6) | (u(1:end-1) >= 1 - 1e-6);
    gsMask = bitand(flags, uint32(8)) ~= 0;

    % Metricas separadas por region de velocidad (w <= wTh vs w > wTh)
    lowIdx = w <= wTh;
    highIdx = w > wTh;
    rmseLow = NaN; rmseHigh = NaN; tvuLow = NaN;
    if any(lowIdx)
        rmseLow = sqrt(mean(err(lowIdx).^2));
        uLow = u(lowIdx);
        if numel(uLow) >= 2, tvuLow = sum(abs(diff(uLow))); else, tvuLow = 0; end
    end
    if any(highIdx)
        rmseHigh = sqrt(mean(err(highIdx).^2));
    end

    e = struct( ...
        "t", t(:), "w", w(:), "r", r(:), "err", err(:), "u", u(:), ...
        "p", pT(:), "i", iT(:), "d", dT(:), "flags", flags(:), "gsMask", gsMask(:), ...
        "W0", w(1), "Tiempo_s", tf, ...
        "RMSE", sqrt(mean(err.^2)), ...
        "RMSE_alta", rmseHigh, ...
        "RMSE_baja", rmseLow, ...
        "IAE", trapz(t, abs(err)), ...
        "ErrorMax", max(abs(err)), ...
        "Variacion_u", sum(abs(diff(u))), ...
        "TVu_baja", tvuLow, ...
        "Saturacion_pct", 100.0 * sum(dt(sat)) / dur, ...
        "GS_pct", 100.0 * mean(double(gsMask)));
end

function [cond, repIdx] = clasificarArchivo(nombreBase)
    s = upper(char(nombreBase));
    tokRep = regexp(s, '_REP(\d+)$', 'tokens', 'once');
    repIdx = 1;
    if ~isempty(tokRep), repIdx = str2double(tokRep{1}); end
    if contains(s, "GS_ON") || endsWith(s, "_ON")
        cond = "GS_ON";
    elseif contains(s, "GS_OFF") || endsWith(s, "_OFF")
        cond = "GS_OFF";
    else
        error("e3gs:Nombre", "No se reconocio GS_OFF o GS_ON en: %s", nombreBase);
    end
end

function reg = cargarRegistro(ruta)
    reg = struct();
    if isfile(ruta)
        try reg = jsondecode(fileread(ruta)); catch; end
    end
end

function T = tablaPorEnsayo(ensayos)
    T = table( ...
        [ensayos.Condicion].', [ensayos.Rep].', [ensayos.Archivo].', [ensayos.W0].', ...
        [ensayos.RMSE].', [ensayos.RMSE_alta].', [ensayos.RMSE_baja].', ...
        [ensayos.IAE].', [ensayos.ErrorMax].', [ensayos.Tiempo_s].', ...
        [ensayos.Variacion_u].', [ensayos.TVu_baja].', ...
        [ensayos.Saturacion_pct].', [ensayos.GS_pct].', ...
        VariableNames=[ ...
            "Condicion", "Rep", "Archivo", "W0", ...
            "RMSE", "RMSE_alta", "RMSE_baja", "IAE", "ErrorMax", "Tiempo_s", ...
            "Variacion_u", "TVu_baja", "Saturacion_pct", "GS_pct"]);
end

function [resumen, ensambles] = agregarPorCondicion(ensayos, porEnsayo, condiciones)
    K = numel(condiciones);
    metricas = ["W0", "RMSE", "RMSE_alta", "RMSE_baja", "IAE", "ErrorMax", ...
                "Tiempo_s", "Variacion_u", "TVu_baja", "Saturacion_pct", "GS_pct"];
    N_vec = zeros(K, 1);
    medias = nan(K, numel(metricas));
    desvs = nan(K, numel(metricas));
    ensambles = struct([]);

    for k = 1:K
        cond = condiciones(k);
        mask = porEnsayo.Condicion == cond;
        subE = ensayos(mask); subT = porEnsayo(mask, :);
        N_vec(k) = numel(subE);
        for m = 1:numel(metricas)
            vals = subT.(metricas(m));
            medias(k, m) = mean(vals, "omitnan");
            if nnz(isfinite(vals)) > 1, desvs(k, m) = std(vals, "omitnan"); end
        end

        tMin = min(arrayfun(@(s) s.t(end), subE));
        tsMed = median(arrayfun(@(s) median(diff(s.t)), subE));
        if ~isfinite(tsMed) || tsMed <= 0, tsMed = 0.02; end
        tComun = (0:tsMed:tMin).';
        nPts = numel(tComun); nRep = numel(subE);
        W = zeros(nPts, nRep); R = zeros(nPts, nRep); E = zeros(nPts, nRep);
        U = zeros(nPts, nRep); P = zeros(nPts, nRep); I = zeros(nPts, nRep);
        D = zeros(nPts, nRep); GS = zeros(nPts, nRep); IAE_ac = zeros(nPts, nRep);
        for j = 1:nRep
            W(:, j) = interp1(subE(j).t, subE(j).w, tComun, "linear", "extrap");
            R(:, j) = interp1(subE(j).t, subE(j).r, tComun, "linear", "extrap");
            E(:, j) = W(:, j) - R(:, j);
            U(:, j) = interp1(subE(j).t, subE(j).u, tComun, "previous", "extrap");
            P(:, j) = interp1(subE(j).t, subE(j).p, tComun, "linear", "extrap");
            I(:, j) = interp1(subE(j).t, subE(j).i, tComun, "linear", "extrap");
            D(:, j) = interp1(subE(j).t, subE(j).d, tComun, "linear", "extrap");
            GS(:, j) = interp1(subE(j).t, double(subE(j).gsMask), tComun, "nearest", "extrap");
            IAE_ac(:, j) = cumtrapz(tComun, abs(E(:, j)));
        end
        ens = struct("Condicion", cond, "N", nRep, "t", tComun, ...
            "w_mean", mean(W, 2), "w_std", stdSeguro(W), ...
            "r_mean", mean(R, 2), ...
            "e_mean", mean(E, 2), "e_std", stdSeguro(E), ...
            "u_mean", mean(U, 2), ...
            "p_mean", mean(P, 2), "i_mean", mean(I, 2), "d_mean", mean(D, 2), ...
            "gs_prob", mean(GS, 2), ...
            "iae_mean", mean(IAE_ac, 2), "iae_std", stdSeguro(IAE_ac));
        ensambles = [ensambles; ens]; %#ok<AGROW>
    end

    resumen = table(condiciones(:), N_vec, VariableNames=["Condicion", "N"]);
    for m = 1:numel(metricas)
        resumen.(metricas(m) + "_media") = medias(:, m);
        resumen.(metricas(m) + "_de") = desvs(:, m);
    end
end

function s = stdSeguro(M)
    if size(M, 2) <= 1, s = zeros(size(M, 1), 1); else, s = std(M, 0, 2); end
end

function imprimirResumenConsola(resumen, wTh)
    fprintf("\n==========================================================================================\n");
    fprintf("  PUNTO EXTRA E3 — GAIN SCHEDULING POR REGIONES DE VELOCIDAD (umbral w <= %.1f rad/s)\n", wTh);
    fprintf("==========================================================================================\n");
    fprintf("%-8s %2s | %10s %10s %10s | %7s %7s %7s %6s %5s\n", ...
        "Cond", "N", "RMSE tot", "RMSE baja", "IAE", "TV_u", "TVu_bj", "GS%", "Sat%", "tf(s)");
    fprintf("%s\n", repmat('-', 1, 98));
    for k = 1:height(resumen)
        fprintf("%-8s %2d | %4.2f+-%4.2f %4.2f+-%4.2f %4.2f+-%4.2f | %7.2f %7.2f %6.1f%% %5.1f%% %5.2f\n", ...
            resumen.Condicion(k), resumen.N(k), ...
            resumen.RMSE_media(k), fillmissing(resumen.RMSE_de(k), "constant", 0), ...
            resumen.RMSE_baja_media(k), fillmissing(resumen.RMSE_baja_de(k), "constant", 0), ...
            resumen.IAE_media(k), fillmissing(resumen.IAE_de(k), "constant", 0), ...
            resumen.Variacion_u_media(k), resumen.TVu_baja_media(k), ...
            resumen.GS_pct_media(k), resumen.Saturacion_pct_media(k), resumen.Tiempo_s_media(k));
    end
    fprintf("%s\n\n", repmat('-', 1, 98));
end

function exportarTablaLatex(T, ruta)
    [fid, msg] = fopen(ruta, "w");
    if fid < 0, error("e3gs:Escritura", "%s: %s", ruta, msg); end
    cierre = onCleanup(@() fclose(fid));
    cols = ["RMSE", "RMSE_baja", "IAE", "Variacion_u", "TVu_baja", "GS_pct", "Tiempo_s"];
    fprintf(fid, "%% Extra E3: PID fijo (GS_OFF) vs Gain Scheduling (GS_ON), media +- DE.\n");
    fprintf(fid, "\\begin{tabular}{lrrrrrrrr}\n\\hline\n");
    fprintf(fid, "Condici\\'on & $n$ & RMSE & RMSE baja & IAE & $\\sum|\\Delta u|$ & $\\text{TV}_{u,\\text{baja}}$ & GS [\\%%] & $t_f$ [s] \\\\\n\\hline\n");
    for k = 1:height(T)
        fprintf(fid, "%s & %d", strrep(char(T.Condicion(k)), "_", "\\_"), T.N(k));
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

function fig = crearFiguraClara(posicion, vis)
    fig = figure(Visible=vis, Color="w", Position=posicion);
    try theme(fig, "light"); catch; end
end

function c = colorGs(cond)
    if cond == "GS_ON", c = [0.13, 0.58, 0.25]; else, c = [0.00, 0.45, 0.74]; end
end

function exportarFig1Comparacion(ensayos, ensambles, resumen, wTh, carpetaFig, guardar, vis)
    fig = crearFiguraClara([80 60 1180 760], vis);
    if guardar && vis == "off", cierre = onCleanup(@() close(fig)); end
    tl = tiledlayout(fig, 2, 2, TileSpacing="compact", Padding="compact");

    % 1) Velocidad vs referencia + umbral w_th
    ax1 = nexttile(tl); hold(ax1, "on"); grid(ax1, "on");
    for k = 1:numel(ensambles)
        ens = ensambles(k); c = colorGs(ens.Condicion);
        sub = ensayos([ensayos.Condicion] == ens.Condicion);
        for j = 1:numel(sub)
            plot(ax1, sub(j).t, sub(j).w, "-", Color=[c, 0.25], LineWidth=0.9, HandleVisibility="off");
        end
        plot(ax1, ens.t, ens.w_mean, "-", Color=c, LineWidth=2.3, ...
            DisplayName=sprintf("%s (t_f=%.2f s)", strrep(char(ens.Condicion), "_", " "), resumen.Tiempo_s_media(k)));
        if ens.Condicion == "GS_ON"
            act = ens.gs_prob >= 0.5;
            plot(ax1, ens.t(act), ens.w_mean(act), "o", Color=[0.05 0.35 0.12], MarkerSize=3.5, MarkerFaceColor=[0.6 0.95 0.6], DisplayName="Region baja (FLAG\_GS)");
        end
    end
    yline(ax1, wTh, "m--", LineWidth=1.3, DisplayName=sprintf("Umbral w_{th}=%.0f rad/s", wTh));
    plot(ax1, ensambles(1).t, ensambles(1).r_mean, "k--", LineWidth=1.3, DisplayName="Referencia \omega_{ref}");
    xlabel(ax1, "Tiempo desde corte (s)"); ylabel(ax1, "Velocidad angular \omega (rad/s)");
    title(ax1, "Trayectoria y conmutacion de regiones de velocidad");
    legend(ax1, Location="northeast", FontSize=8.5);

    % 2) Error con banda +-1 sigma
    ax2 = nexttile(tl); hold(ax2, "on"); grid(ax2, "on");
    yline(ax2, 0, "k:", LineWidth=1.1, HandleVisibility="off");
    for k = 1:numel(ensambles)
        ens = ensambles(k); c = colorGs(ens.Condicion);
        if ens.N >= 2
            fill(ax2, [ens.t; flipud(ens.t)], ...
                [ens.e_mean + ens.e_std; flipud(ens.e_mean - ens.e_std)], ...
                c, FaceAlpha=0.14, EdgeColor="none", HandleVisibility="off");
        end
        plot(ax2, ens.t, ens.e_mean, "-", Color=c, LineWidth=2.1, ...
            DisplayName=sprintf("%s (RMSE=%.2f, baja=%.2f)", strrep(char(ens.Condicion), "_", " "), ...
                resumen.RMSE_media(k), resumen.RMSE_baja_media(k)));
    end
    xlabel(ax2, "Tiempo desde corte (s)"); ylabel(ax2, "Error e(t) = \omega - \omega_{ref} (rad/s)");
    title(ax2, "Error de seguimiento global y en region baja");
    legend(ax2, Location="best", Interpreter="none");

    % 3) Accion de freno u(t)
    ax3 = nexttile(tl); hold(ax3, "on"); grid(ax3, "on");
    for k = 1:numel(ensambles)
        ens = ensambles(k); c = colorGs(ens.Condicion);
        stairs(ax3, ens.t, ens.u_mean, "-", Color=c, LineWidth=2.0, ...
            DisplayName=sprintf("%s (TV_u=%.2f, TVu_baja=%.2f)", strrep(char(ens.Condicion), "_", " "), ...
                resumen.Variacion_u_media(k), resumen.TVu_baja_media(k)));
        if ens.Condicion == "GS_ON"
            act = ens.gs_prob >= 0.5;
            plot(ax3, ens.t(act), ens.u_mean(act), "o", Color=[0.05 0.35 0.12], MarkerSize=3.5, MarkerFaceColor=[0.6 0.95 0.6], DisplayName="Region baja activa");
        end
    end
    ylim(ax3, [-0.04, 0.50]); yline(ax3, 0, "k:", HandleVisibility="off");
    xlabel(ax3, "Tiempo desde corte (s)"); ylabel(ax3, "Accion de freno u(t) [0..1]");
    title(ax3, "Esfuerzo de freno (transferencia suave entre regiones)");
    legend(ax3, Location="northeast", Interpreter="none");

    % 4) IAE acumulado
    ax4 = nexttile(tl); hold(ax4, "on"); grid(ax4, "on");
    for k = 1:numel(ensambles)
        ens = ensambles(k); c = colorGs(ens.Condicion);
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

    title(tl, "PUNTO EXTRA E3 — GAIN SCHEDULING POR REGIONES DE VELOCIDAD (GS OFF vs GS ON)", FontWeight="bold", FontSize=12.5);
    if guardar
        exportgraphics(fig, fullfile(carpetaFig, "fig1_gs_comparacion.png"), Resolution=300);
    end
end

function exportarFig2Metricas(resumen, wTh, carpetaFig, guardar, vis)
    fig = crearFiguraClara([100 80 1200 700], vis);
    if guardar && vis == "off", cierre = onCleanup(@() close(fig)); end
    tl = tiledlayout(fig, 2, 3, TileSpacing="compact", Padding="compact");
    K = height(resumen);
    etiquetasX = arrayfun(@(s) strrep(char(s), "_", " "), resumen.Condicion, UniformOutput=false);

    specs = { ...
        "RMSE",        "RMSE global (rad/s)",          "RMSE total",                             "%.2f"; ...
        "RMSE_baja",   "RMSE baja vel. (rad/s)",       sprintf("RMSE region baja (w<=%.0f)", wTh),"%.2f"; ...
        "IAE",         "IAE (rad)",                    "Error acumulado IAE",                    "%.2f"; ...
        "TVu_baja",    "TV_u en region baja",          "Suavidad servo en baja vel.",            "%.2f"; ...
        "GS_pct",      "Tiempo con FLAG\_GS (%)",      "Tiempo en region baja (%)",              "%.1f%%"; ...
        "Tiempo_s",    "Tiempo hasta w_{stop} (s)",    "Duracion de frenado t_f",                "%.2f s" ...
    };

    for s = 1:size(specs, 1)
        ax = nexttile(tl); hold(ax, "on"); grid(ax, "on");
        y = resumen.(specs{s, 1} + "_media");
        e = resumen.(specs{s, 1} + "_de");
        b = bar(ax, 1:K, y, FaceColor="flat", BarWidth=0.52);
        for k = 1:K, b.CData(k, :) = colorGs(resumen.Condicion(k)); end
        validE = isfinite(e) & (e > 0);
        if any(validE), errorbar(ax, find(validE), y(validE), e(validE), "k.", LineWidth=1.3, CapSize=6); end
        yMax = max(y + max(0, fillmissing(e, "constant", 0)));
        if ~isfinite(yMax) || yMax <= 0, yMax = 1; end
        ylim(ax, [0, yMax * 1.25]);
        for k = 1:K
            if isfinite(y(k))
                yTop = y(k) + max(0, fillmissing(e(k), "constant", 0));
                text(ax, k, yTop + 0.04 * yMax, sprintf(specs{s, 4}, y(k)), ...
                    HorizontalAlignment="center", VerticalAlignment="bottom", FontSize=9.5, FontWeight="bold");
            end
        end
        xticks(ax, 1:K); xticklabels(ax, etiquetasX); ax.TickLabelInterpreter = "none";
        ylabel(ax, specs{s, 2}); title(ax, specs{s, 3});
    end

    title(tl, "PUNTO EXTRA E3 — METRICAS GLOBALES Y EN REGION BAJA (MEDIA \pm 1\sigma)", FontWeight="bold", FontSize=12.5);
    if guardar
        exportgraphics(fig, fullfile(carpetaFig, "fig2_gs_metricas.png"), Resolution=300);
    end
end

function exportarFig3Componentes(ensambles, resumen, wTh, carpetaFig, guardar, vis)
    K = numel(ensambles);
    fig = crearFiguraClara([90 80 max(860, 480 * K) 440], vis);
    if guardar && vis == "off", cierre = onCleanup(@() close(fig)); end
    tl = tiledlayout(fig, 1, K, TileSpacing="compact", Padding="compact");

    for k = 1:K
        ens = ensambles(k);
        ax = nexttile(tl); hold(ax, "on"); grid(ax, "on");
        % Sombreado de region baja activa
        if ens.Condicion == "GS_ON"
            idxLow = find(ens.gs_prob >= 0.5, 1, "first");
            if ~isempty(idxLow)
                t0 = ens.t(idxLow);
                fill(ax, [t0, ens.t(end), ens.t(end), t0], [-0.45, -0.45, 0.50, 0.50], ...
                    [0.85, 0.96, 0.87], FaceAlpha=0.55, EdgeColor="none", ...
                    DisplayName=sprintf("Region baja (w<=%.0f)", wTh));
            end
        end
        plot(ax, ens.t, ens.p_mean, "-", Color=[0.12 0.47 0.71], LineWidth=1.7, DisplayName="P[k]");
        plot(ax, ens.t, ens.i_mean, "-", Color=[0.90 0.49 0.13], LineWidth=1.8, DisplayName="I[k] (bumpless)");
        plot(ax, ens.t, ens.d_mean, "-", Color=[0.58 0.40 0.74], LineWidth=1.6, DisplayName="D[k]");
        stairs(ax, ens.t, ens.u_mean, "k-", LineWidth=2.0, DisplayName="u[k]");
        yline(ax, 0, "k:", HandleVisibility="off");
        ylim(ax, [-0.40, 0.42]);
        xlabel(ax, "Tiempo desde corte (s)"); ylabel(ax, "Contribucion al freno u");
        title(ax, sprintf("%s (GS activo %.0f%%, TV_u baja=%.2f)", ...
            strrep(char(ens.Condicion), "_", " "), resumen.GS_pct_media(k), resumen.TVu_baja_media(k)), ...
            Interpreter="none", FontWeight="bold");
        legend(ax, Location="southeast", FontSize=8.5);
    end

    title(tl, "PUNTO EXTRA E3 — TRANSFERENCIA SUAVE (BUMPLESS) DE COMPONENTES P, I, D", FontWeight="bold", FontSize=12.5);
    if guardar
        exportgraphics(fig, fullfile(carpetaFig, "fig3_gs_componentes_regiones.png"), Resolution=300);
    end
end
