function resultado = analizar_pert(opciones)
% ANALIZAR_PERT  Evalua rechazo de perturbaciones: PID_NORMAL vs PID_PERT vs OPEN_PERT (E4).
%
% Calcula metricas globales y de recuperacion post-perturbacion (t > t_fin),
% verifica el pulso fisico real en servo_deg, exporta tabla_e4_pert.tex,
% resumen_e4_pert.csv, e4_pert_resultado.mat y 3 figuras limpias (300 dpi).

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
        error("e4pert:SinCarpeta", "No existe la carpeta de CSV: %s", opciones.CarpetaCsv);
    end

    reg = cargarRegistro(fullfile(opciones.CarpetaCsv, "registro_e4.json"));
    t1 = 0.25; t2 = 0.55; du = 0.45; rRefDef = 34.778; wStopDef = 5.0;
    if isstruct(reg)
        if isfield(reg, "t_ini_ms"), t1 = double(reg.t_ini_ms) / 1000.0; end
        if isfield(reg, "t_fin_ms"), t2 = double(reg.t_fin_ms) / 1000.0; end
        if isfield(reg, "du"), du = double(reg.du); end
        if isfield(reg, "r_ref"), rRefDef = double(reg.r_ref); end
        if isfield(reg, "w_stop"), wStopDef = double(reg.w_stop); end
    end

    archivos = dir(fullfile(opciones.CarpetaCsv, "*.csv"));
    archivos = archivos(~arrayfun(@(a) contains(lower(a.name), ".partial"), archivos));
    if isempty(archivos)
        error("e4pert:SinDatos", "No se encontraron archivos CSV en: %s", opciones.CarpetaCsv);
    end

    ensayos = struct([]);
    for k = 1:numel(archivos)
        ruta = string(fullfile(archivos(k).folder, archivos(k).name));
        nombreBase = string(erase(archivos(k).name, ".csv"));
        [cond, ctrl, repIdx] = clasificarArchivo(nombreBase);
        e = leerEnsayoPert(ruta, ctrl, rRefDef, wStopDef, t1, t2);
        e.Archivo = string(archivos(k).name);
        e.Condicion = cond;
        e.Control = ctrl;
        e.Rep = repIdx;
        ensayos = [ensayos; e]; %#ok<AGROW>
    end

    ordenDeseado = ["PID_NORMAL", "PID_PERT", "OPEN_PERT"];
    presentes = unique([ensayos.Condicion], "stable");
    condiciones = intersect(ordenDeseado, presentes, "stable");
    resto = setdiff(presentes, condiciones, "stable");
    condiciones = [condiciones(:); sort(resto(:))];

    porEnsayo = tablaPorEnsayo(ensayos);
    [resumen, ensambles] = agregarPorCondicion(ensayos, porEnsayo, condiciones);

    imprimirResumenConsola(resumen, t1, t2, du);

    if ~isfolder(opciones.CarpetaSalida), mkdir(opciones.CarpetaSalida); end
    exportarTablaLatex(resumen, fullfile(opciones.CarpetaSalida, "tabla_e4_pert.tex"));
    writetable(resumen, fullfile(opciones.CarpetaSalida, "resumen_e4_pert.csv"));

    resultado = struct("condiciones", condiciones, "porEnsayo", porEnsayo, ...
        "resumen", resumen, "ensambles", ensambles, "ensayos", ensayos, ...
        "t1", t1, "t2", t2, "du", du);
    save(fullfile(opciones.CarpetaSalida, "e4_pert_resultado.mat"), ...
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

        exportarFig1Comparacion(ensayos, ensambles, resumen, t1, t2, du, opciones.CarpetaFiguras, opciones.GuardarFiguras, vis);
        exportarFig2Metricas(resumen, opciones.CarpetaFiguras, opciones.GuardarFiguras, vis);
        exportarFig3Repeticiones(ensayos, ensambles, porEnsayo, t1, t2, opciones.CarpetaFiguras, opciones.GuardarFiguras, vis);
    end
end

function e = leerEnsayoPert(ruta, ~, rRefDef, wStopDef, t1, t2)
    T = frenado.leerCSV(ruta);
    cols = string(T.Properties.VariableNames);
    esRunpid = ismember("ctrl_mode", cols);

    meta = regexprep(ruta, '\.csv$', '.capture.json', 'ignorecase');
    paradaConfirmada = false;
    if isfile(meta)
        cap = jsondecode(fileread(meta));
        validos = ["parada_detectada", "duracion_maxima", "w_final_alcanzada"];
        if ~isfield(cap, "status") || string(cap.status) ~= "complete" || ...
           ~isfield(cap, "rows") || cap.rows ~= height(T) || ...
           ~isfield(cap, "result") || ~ismember(string(cap.result), validos)
            error("e4pert:CapturaIncompleta", "Captura invalida: %s", ruta);
        end
        paradaConfirmada = ismember(string(cap.result), ["parada_detectada", "w_final_alcanzada"]);
    end

    post = upper(strip(string(T.phase))) ~= "PRE";
    t_ms = T.t_ms(post);
    t = (t_ms - t_ms(1)) / 1000.0;
    u = T.u_brake(post);
    servo = T.servo_deg(post);

    if esRunpid
        w = T.w_meas(post);
        r = T.w_ref(post);
        wStop = wStopDef;
        if ~isfinite(wStop), wStop = min(r); end
    else
        w = T.rad_s(post);
        wStop = wStopDef;
        r = frenado.referenciaRampa(t, w(1), rRefDef, wStop);
    end

    idxParada = find(w <= wStop, 1);
    tf = NaN;
    if ~isempty(idxParada)
        if idxParada >= 2
            frac = min(max((w(idxParada-1) - wStop) / max(w(idxParada-1) - w(idxParada), eps), 0), 1);
            tf = t(idxParada-1) + frac * (t(idxParada) - t(idxParada-1));
            rango = 1:idxParada;
            t = t(rango); w = w(rango); r = r(rango); u = u(rango); servo = servo(rango);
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

    % Metricas de ventana de perturbacion y recuperacion posterior
    enVentana = (t >= t1) & (t <= t2);
    postVentana = t > t2;
    rmsePost = NaN;
    if any(postVentana)
        rmsePost = sqrt(mean(err(postVentana).^2));
    end
    servoPicoPert = NaN;
    if any(enVentana)
        servoPicoPert = max(servo(enVentana));
    end

    e = struct( ...
        "t", t(:), "w", w(:), "r", r(:), "err", err(:), "u", u(:), "servo", servo(:), ...
        "W0", w(1), "Tiempo_s", tf, ...
        "RMSE", sqrt(mean(err.^2)), ...
        "RMSE_post", rmsePost, ...
        "IAE", trapz(t, abs(err)), ...
        "ErrorMax", max(abs(err)), ...
        "Variacion_u", sum(abs(diff(u))), ...
        "Saturacion_pct", 100.0 * sum(dt(sat)) / dur, ...
        "ServoMaxPert_deg", servoPicoPert);
end

function [cond, ctrl, repIdx] = clasificarArchivo(nombreBase)
    s = upper(char(nombreBase));
    tokRep = regexp(s, '_REP(\d+)$', 'tokens', 'once');
    repIdx = 1;
    if ~isempty(tokRep), repIdx = str2double(tokRep{1}); end
    if contains(s, "OPEN")
        cond = "OPEN_PERT"; ctrl = "OPEN";
    elseif contains(s, "NORMAL")
        cond = "PID_NORMAL"; ctrl = "PID";
    elseif contains(s, "PID") && contains(s, "PERT")
        cond = "PID_PERT"; ctrl = "PID";
    else
        error("e4pert:Nombre", "No se reconocio PID_NORMAL, PID_PERT o OPEN_PERT en: %s", nombreBase);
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
        [ensayos.Condicion].', [ensayos.Control].', [ensayos.Rep].', [ensayos.Archivo].', ...
        [ensayos.W0].', [ensayos.RMSE].', [ensayos.RMSE_post].', [ensayos.IAE].', ...
        [ensayos.ErrorMax].', [ensayos.Tiempo_s].', [ensayos.Variacion_u].', ...
        [ensayos.Saturacion_pct].', [ensayos.ServoMaxPert_deg].', ...
        VariableNames=[ ...
            "Condicion", "Control", "Rep", "Archivo", "W0", "RMSE", "RMSE_post", ...
            "IAE", "ErrorMax", "Tiempo_s", "Variacion_u", "Saturacion_pct", "ServoMaxPert_deg"]);
end

function [resumen, ensambles] = agregarPorCondicion(ensayos, porEnsayo, condiciones)
    K = numel(condiciones);
    metricas = ["W0", "RMSE", "RMSE_post", "IAE", "ErrorMax", "Tiempo_s", ...
                "Variacion_u", "Saturacion_pct", "ServoMaxPert_deg"];
    N_vec = zeros(K, 1);
    medias = nan(K, numel(metricas)); desvs = nan(K, numel(metricas));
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
        U = zeros(nPts, nRep); SV = zeros(nPts, nRep);
        for j = 1:nRep
            W(:, j)  = interp1(subE(j).t, subE(j).w, tComun, "linear", "extrap");
            R(:, j)  = interp1(subE(j).t, subE(j).r, tComun, "linear", "extrap");
            E(:, j)  = W(:, j) - R(:, j);
            U(:, j)  = interp1(subE(j).t, subE(j).u, tComun, "previous", "extrap");
            SV(:, j) = interp1(subE(j).t, subE(j).servo, tComun, "previous", "extrap");
        end
        ens = struct("Condicion", cond, "N", nRep, "t", tComun, ...
            "w_mean", mean(W, 2), "w_std", stdSeguro(W), ...
            "r_mean", mean(R, 2), ...
            "e_mean", mean(E, 2), "e_std", stdSeguro(E), ...
            "u_mean", mean(U, 2), "servo_mean", mean(SV, 2));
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

function imprimirResumenConsola(resumen, t1, t2, du)
    fprintf("\n==========================================================================================\n");
    fprintf("  PUNTO EXTRA E4 — RECHAZO DE PERTURBACIONES (ventana [%.2f..%.2f] s, du=%+.2f)\n", t1, t2, du);
    fprintf("==========================================================================================\n");
    fprintf("%-11s %2s | %10s %10s %10s %6s | %6s %6s %6s %7s\n", ...
        "Condicion", "N", "RMSE tot", "RMSE post", "IAE", "|e|max", "tf(s)", "TV_u", "Sat%", "SrvMax");
    fprintf("%s\n", repmat('-', 1, 98));
    for k = 1:height(resumen)
        fprintf("%-11s %2d | %4.2f+-%4.2f %4.2f+-%4.2f %4.2f+-%4.2f %6.2f | %6.2f %6.2f %5.1f%% %6.1f°\n", ...
            resumen.Condicion(k), resumen.N(k), ...
            resumen.RMSE_media(k), fillmissing(resumen.RMSE_de(k), "constant", 0), ...
            resumen.RMSE_post_media(k), fillmissing(resumen.RMSE_post_de(k), "constant", 0), ...
            resumen.IAE_media(k), fillmissing(resumen.IAE_de(k), "constant", 0), ...
            resumen.ErrorMax_media(k), resumen.Tiempo_s_media(k), ...
            resumen.Variacion_u_media(k), resumen.Saturacion_pct_media(k), ...
            resumen.ServoMaxPert_deg_media(k));
    end
    fprintf("%s\n\n", repmat('-', 1, 98));
end

function exportarTablaLatex(T, ruta)
    [fid, msg] = fopen(ruta, "w");
    if fid < 0, error("e4pert:Escritura", "%s: %s", ruta, msg); end
    cierre = onCleanup(@() fclose(fid));
    cols = ["RMSE", "RMSE_post", "IAE", "ErrorMax", "Tiempo_s", "ServoMaxPert_deg"];
    fprintf(fid, "%% Extra E4: Rechazo de perturbaciones (media +- DE).\n");
    fprintf(fid, "\\begin{tabular}{lrrrrrrr}\n\\hline\n");
    fprintf(fid, "Condici\\'on & $n$ & RMSE & RMSE post & IAE & $|e|_{\\max}$ & $t_f$ [s] & Servo max [$^\\circ$] \\\\\n\\hline\n");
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

function c = colorPert(cond)
    switch char(cond)
        case "PID_NORMAL", c = [0.00, 0.45, 0.74]; % azul
        case "PID_PERT",   c = [0.13, 0.58, 0.25]; % verde
        case "OPEN_PERT",  c = [0.85, 0.33, 0.10]; % naranja/rojo
        otherwise,         c = [0.40, 0.40, 0.40];
    end
end

function sombreadoPert(ax, t1, t2, yLim)
    fill(ax, [t1, t2, t2, t1], [yLim(1), yLim(1), yLim(2), yLim(2)], ...
        [0.95, 0.85, 0.85], FaceAlpha=0.45, EdgeColor="none", ...
        DisplayName=sprintf("Perturbacion [%.2f, %.2f] s", t1, t2));
end

function exportarFig1Comparacion(ensayos, ensambles, resumen, t1, t2, du, carpetaFig, guardar, vis)
    fig = crearFiguraClara([80 60 1180 760], vis);
    if guardar && vis == "off", cierre = onCleanup(@() close(fig)); end
    tl = tiledlayout(fig, 2, 2, TileSpacing="compact", Padding="compact");

    % 1) Velocidad vs referencia
    ax1 = nexttile(tl); hold(ax1, "on"); grid(ax1, "on");
    sombreadoPert(ax1, t1, t2, [0, 46]);
    for k = 1:numel(ensambles)
        ens = ensambles(k); c = colorPert(ens.Condicion);
        sub = ensayos([ensayos.Condicion] == ens.Condicion);
        for j = 1:numel(sub)
            plot(ax1, sub(j).t, sub(j).w, "-", Color=[c, 0.25], LineWidth=0.9, HandleVisibility="off");
        end
        plot(ax1, ens.t, ens.w_mean, "-", Color=c, LineWidth=2.3, ...
            DisplayName=sprintf("%s (t_f=%.2f s)", strrep(char(ens.Condicion), "_", " "), resumen.Tiempo_s_media(k)));
    end
    plot(ax1, ensambles(1).t, ensambles(1).r_mean, "k--", LineWidth=1.4, DisplayName="Referencia \omega_{ref}");
    ylim(ax1, [0, 45]);
    xlabel(ax1, "Tiempo desde corte (s)"); ylabel(ax1, "Velocidad angular \omega (rad/s)");
    title(ax1, "Trayectoria y recuperacion tras la perturbacion");
    legend(ax1, Location="northeast", FontSize=8.5);

    % 2) Error de seguimiento
    ax2 = nexttile(tl); hold(ax2, "on"); grid(ax2, "on");
    sombreadoPert(ax2, t1, t2, [-20, 15]);
    yline(ax2, 0, "k:", LineWidth=1.1, HandleVisibility="off");
    for k = 1:numel(ensambles)
        ens = ensambles(k); c = colorPert(ens.Condicion);
        if ens.N >= 2
            fill(ax2, [ens.t; flipud(ens.t)], ...
                [ens.e_mean + ens.e_std; flipud(ens.e_mean - ens.e_std)], ...
                c, FaceAlpha=0.14, EdgeColor="none", HandleVisibility="off");
        end
        plot(ax2, ens.t, ens.e_mean, "-", Color=c, LineWidth=2.1, ...
            DisplayName=sprintf("%s (RMSE=%.2f, post=%.2f)", strrep(char(ens.Condicion), "_", " "), ...
                resumen.RMSE_media(k), resumen.RMSE_post_media(k)));
    end
    ylim(ax2, [-18, 12]);
    xlabel(ax2, "Tiempo desde corte (s)"); ylabel(ax2, "Error e(t) = \omega - \omega_{ref} (rad/s)");
    title(ax2, "Error de seguimiento (banda \pm1\sigma)");
    legend(ax2, Location="southeast", Interpreter="none", FontSize=8.5);

    % 3) Comando del controlador u_ctrl(t)
    ax3 = nexttile(tl); hold(ax3, "on"); grid(ax3, "on");
    sombreadoPert(ax3, t1, t2, [-0.05, 1.05]);
    for k = 1:numel(ensambles)
        ens = ensambles(k); c = colorPert(ens.Condicion);
        stairs(ax3, ens.t, ens.u_mean, "-", Color=c, LineWidth=2.1, ...
            DisplayName=sprintf("%s (TV_u=%.2f, Sat=%.0f%%)", strrep(char(ens.Condicion), "_", " "), ...
                resumen.Variacion_u_media(k), resumen.Saturacion_pct_media(k)));
    end
    ylim(ax3, [-0.05, 1.05]); yline(ax3, [0 1], "k:", HandleVisibility="off");
    xlabel(ax3, "Tiempo desde corte (s)"); ylabel(ax3, "Comando u_{ctrl}(t) [0..1]");
    title(ax3, "Respuesta del controlador (PID retira freno durante perturbacion)");
    legend(ax3, Location="northeast", Interpreter="none", FontSize=8.5);

    % 4) Angulo fisico real del servo (evidencia de la perturbacion fisica)
    ax4 = nexttile(tl); hold(ax4, "on"); grid(ax4, "on");
    sombreadoPert(ax4, t1, t2, [45, 66]);
    for k = 1:numel(ensambles)
        ens = ensambles(k); c = colorPert(ens.Condicion);
        stairs(ax4, ens.t, ens.servo_mean, "-", Color=c, LineWidth=2.1, ...
            DisplayName=sprintf("%s (max=%.1f°)", strrep(char(ens.Condicion), "_", " "), ...
                resumen.ServoMaxPert_deg_media(k)));
    end
    ylim(ax4, [45.5, 65.5]); yline(ax4, [47, 52, 64], "k:", HandleVisibility="off");
    xlabel(ax4, "Tiempo desde corte (s)"); ylabel(ax4, "Angulo fisico servo (deg)");
    title(ax4, sprintf("Evidencia fisica del pulso de perturbacion (du=%+.2f)", du));
    legend(ax4, Location="northeast", Interpreter="none", FontSize=8.5);

    title(tl, "PUNTO EXTRA E4 — RECHAZO DE PERTURBACIONES (PID vs LAZO ABIERTO)", FontWeight="bold", FontSize=13);
    if guardar
        exportgraphics(fig, fullfile(carpetaFig, "fig1_pert_comparacion.png"), Resolution=300);
    end
end

function exportarFig2Metricas(resumen, carpetaFig, guardar, vis)
    fig = crearFiguraClara([100 80 1240 720], vis);
    if guardar && vis == "off", cierre = onCleanup(@() close(fig)); end
    tl = tiledlayout(fig, 2, 3, TileSpacing="compact", Padding="compact");
    K = height(resumen);
    etiquetasX = arrayfun(@(s) strrep(char(s), "_", " "), resumen.Condicion, UniformOutput=false);

    specs = { ...
        "RMSE",             "RMSE global (rad/s)",       "Error RMSE total",               "%.2f"; ...
        "RMSE_post",        "RMSE post-pert. (rad/s)",   "Recuperacion post-perturbacion", "%.2f"; ...
        "IAE",              "IAE acumulado (rad)",       "Error acumulado IAE",            "%.2f"; ...
        "ErrorMax",         "Error pico |e|_{max}",      "Desviacion maxima |e|_{max}",    "%.2f"; ...
        "Tiempo_s",         "Tiempo hasta w_{stop} (s)", "Duracion de frenado t_f",        "%.2f s"; ...
        "ServoMaxPert_deg", "Angulo pico servo (deg)",   "Pico fisico en actuador",        "%.1f°" ...
    };

    for s = 1:size(specs, 1)
        ax = nexttile(tl); hold(ax, "on"); grid(ax, "on");
        y = resumen.(specs{s, 1} + "_media");
        e = resumen.(specs{s, 1} + "_de");
        b = bar(ax, 1:K, y, FaceColor="flat", BarWidth=0.55);
        for k = 1:K, b.CData(k, :) = colorPert(resumen.Condicion(k)); end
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
        ax.XAxis.FontSize = 8.5; xtickangle(ax, 12);
        ylabel(ax, specs{s, 2}); title(ax, specs{s, 3});
    end

    title(tl, "PUNTO EXTRA E4 — METRICAS DE RECHAZO DE PERTURBACIONES (MEDIA \pm 1\sigma)", FontWeight="bold", FontSize=12.5);
    if guardar
        exportgraphics(fig, fullfile(carpetaFig, "fig2_pert_metricas.png"), Resolution=300);
    end
end

function exportarFig3Repeticiones(ensayos, ensambles, porEnsayo, t1, t2, carpetaFig, guardar, vis)
    K = numel(ensambles);
    fig = crearFiguraClara([90 70 max(960, 380 * K) 440], vis);
    if guardar && vis == "off", cierre = onCleanup(@() close(fig)); end
    tl = tiledlayout(fig, 1, K, TileSpacing="compact", Padding="compact");

    for k = 1:K
        ens = ensambles(k); c = colorPert(ens.Condicion);
        mask = [ensayos.Condicion] == ens.Condicion;
        subE = ensayos(mask); subT = porEnsayo(mask, :);
        ax = nexttile(tl); hold(ax, "on"); grid(ax, "on");
        sombreadoPert(ax, t1, t2, [0, 46]);
        for j = 1:numel(subE)
            plot(ax, subE(j).t, subE(j).w, "-", LineWidth=1.1, ...
                DisplayName=sprintf("Rep %d (RMSE=%.2f)", subE(j).Rep, subT.RMSE(j)));
        end
        plot(ax, ens.t, ens.w_mean, "-", Color=c, LineWidth=2.4, DisplayName="Promedio");
        plot(ax, ens.t, ens.r_mean, "k--", LineWidth=1.3, DisplayName="Referencia");
        ylim(ax, [0, 45]);
        xlabel(ax, "Tiempo desde corte (s)"); ylabel(ax, "\omega (rad/s)");
        title(ax, sprintf("%s (N=%d)", strrep(char(ens.Condicion), "_", " "), ens.N), ...
            Interpreter="none", FontWeight="bold");
        legend(ax, Location="northeast", FontSize=8);
    end

    title(tl, "PUNTO EXTRA E4 — REPETIBILIDAD ANTE PERTURBACION REPRODUCIBLE", FontWeight="bold", FontSize=12.5);
    if guardar
        exportgraphics(fig, fullfile(carpetaFig, "fig3_pert_repeticiones.png"), Resolution=300);
    end
end
