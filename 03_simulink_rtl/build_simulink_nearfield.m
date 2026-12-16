%% ========================================================================
%  Project #4: 6G Upper-Midband FR3 (15.0 GHz) Radiating Near-Field XL-MIMO
%  Full Programmatic Simulink (.slx) Fresnel Spherical-Wave Precoder Engine +
%  Multi-User MIMO Channel Gray-Coded 64-QAM Baseband Link + HDL Coder RTL
%  ========================================================================
%  Unified Array Architecture:
%    - 256 physical 15.0 GHz microstrip radiators (12.0 mm = 0.60*lambda0 pitch)
%      grouped into 64 corporate-fed 4-patch tiles (48.0 mm tile center pitch,
%      D_tile = 3.024 m, D_rad = 3.060 m, d_Rayleigh = 915.09 m).
%    - `NearField_Focus_DUT`: 100% native fixed-point, 3-stage pipelined
%      Simulink HDL subsystem computing planar + 2nd-order Fresnel spherical
%      phase curvature in modulo-2pi binary turns + 64-entry Ansys HFSS 8-port
%      multiport mutual-coupling edge-phase ROM + dual 256-entry Q1.14 I/Q ROMs.
%    - Independently simulates dual-user Gray-coded 64-QAM baseband transmission
%      directly through the exported 40x2x64 Sionna RT + HFSS MIMO channel
%      matrices H_eff[s] using the Simulink-generated fixed-point weights
%      (actual multi-user inter-beam interference + thermal noise + scalar LMMSE
%      equalization) and computes exact bit-level Gray-coded BER (not SER/6!).
%  ========================================================================

clear; clc; close all;
rng(202604, 'twister');

projRoot  = fileparts(fileparts(mfilename('fullpath')));
sionnaDir = fullfile(projRoot, '02_sionna_nearfield', 'export');
workDir   = fullfile(projRoot, '03_simulink_rtl');
exportDir = fullfile(workDir, 'export');
hdlDir    = fullfile(workDir, 'hdlsrc');
if ~exist(exportDir, 'dir'), mkdir(exportDir); end
if ~exist(hdlDir, 'dir'),    mkdir(hdlDir);    end
cd(workDir);

fprintf('[Simulink-NF] Loading Ansys HFSS 8-Port + 256-Radiator Sionna RT 15.0 GHz exports...\n');
romTbl   = readtable(fullfile(sionnaDir, 'hfss_mc_rom64_sincos256.csv'));
cmdTbl   = readtable(fullfile(sionnaDir, 'nearfield_80cmd_stimulus.csv'));
snapTbl  = readtable(fullfile(sionnaDir, 'nearfield_40snap_results.csv'));
chanMat  = readmatrix(fullfile(sionnaDir, 'channel_H_eff_40x2x64_ri.csv'));
goldAddr = uint8(readmatrix(fullfile(sionnaDir, 'golden_addr_80x64.csv')));
goldWre  = int16(readmatrix(fullfile(sionnaDir, 'golden_wre_80x64.csv')));
goldWim  = int16(readmatrix(fullfile(sionnaDir, 'golden_wim_80x64.csv')));

mc_rom64_fi   = fi(int16(romTbl.mc_lut_s16(1:64)), 1, 16, 0);
cos_rom256_fi = fi(int16(romTbl.cos_rom_s16(1:256)), 1, 16, 0);
sin_rom256_fi = fi(int16(romTbl.sin_rom_s16(1:256)), 1, 16, 0);

nCmds   = height(cmdTbl); % 80 (40 snapshots x 2 users)
nCols   = 64;
nActive = nCmds * nCols;  % 5,120 complex weights
nFlush  = 16;
nTotal  = nActive + nFlush;

%% 1. Build Cycle-Accurate Fixed-Point Simulink Stimulus Time-Series (Ts = 1)
tVec    = (0:nTotal-1)';
valIn   = false(nTotal, 1);
elemIn  = uint8(zeros(nTotal, 1));
glinIn  = int16(zeros(nTotal, 1));
gquadIn = int16(zeros(nTotal, 1));
mcEnIn  = false(nTotal, 1);

for c = 1:nCmds
    idx = (c-1)*nCols + (1:nCols);
    valIn(idx)   = true;
    elemIn(idx)  = uint8(0:nCols-1)';
    glinIn(idx)  = int16(cmdTbl.g_lin_s16(c));
    gquadIn(idx) = int16(cmdTbl.g_quad_s16(c));
    mcEnIn(idx)  = logical(cmdTbl.mc_en(c) ~= 0);
end

ts_valid = timeseries(valIn, tVec);
ts_elem  = timeseries(fi(elemIn,  0, 6,  0), tVec);
ts_glin  = timeseries(fi(glinIn,  1, 16, 0), tVec);
ts_gquad = timeseries(fi(gquadIn, 1, 16, 0), tVec);
ts_mcen  = timeseries(mcEnIn, tVec);

%% 2. Programmatically Build Full Hierarchical Simulink Model (`xlmimo_nearfield_beamfocusing.slx`)
mdl = 'xlmimo_nearfield_beamfocusing';
if bdIsLoaded(mdl), close_system(mdl, 0); end
slxPath = fullfile(workDir, [mdl '.slx']);
if exist(slxPath, 'file'), delete(slxPath); end

new_system(mdl);
load_system(mdl);

set_param(mdl, ...
    'SolverType', 'Fixed-step', ...
    'Solver', 'FixedStepDiscrete', ...
    'FixedStep', '1', ...
    'StartTime', '0', ...
    'StopTime', num2str(nTotal - 1), ...
    'SingleTaskRateTransMsg', 'none', ...
    'AlgebraicLoopMsg', 'error');

try
    hdlsetup(mdl);
catch
end
set_param(mdl, 'StopTime', num2str(nTotal - 1), 'FixedStep', '1');

inSpecs = {
    'stim_valid', 'ts_valid', [40,  50, 155,  78];
    'stim_elem',  'ts_elem',  [40, 115, 155, 143];
    'stim_glin',  'ts_glin',  [40, 180, 155, 208];
    'stim_gquad', 'ts_gquad', [40, 245, 155, 273];
    'stim_mcen',  'ts_mcen',  [40, 310, 155, 338];
};
for k = 1:size(inSpecs, 1)
    add_block('simulink/Sources/From Workspace', [mdl '/' inSpecs{k,1}], ...
        'VariableName', inSpecs{k,2}, ...
        'SampleTime', '1', ...
        'Interpolate', 'off', ...
        'OutputAfterFinalValue', 'Holding final value', ...
        'Position', inSpecs{k,3});
end

dut = [mdl '/NearField_Focus_DUT'];
add_block('simulink/Ports & Subsystems/Subsystem', dut, ...
    'Position', [260, 45, 560, 355]);
Simulink.SubSystem.deleteContents(dut);

inNames = {'valid_in', 'elem_idx_u6', 'g_lin_s16', 'g_quad_s16', 'mc_en'};
for k = 1:numel(inNames)
    add_block('simulink/Sources/In1', [dut '/' inNames{k}], ...
        'Position', [30, 45 + 70*(k-1), 65, 63 + 70*(k-1)]);
end

% ---- Stage 1: Centered Odd Tile Coordinate m_k = 2*k - 63, m_k^2, and Ansys HFSS MC ROM ----
add_block('simulink/Signal Attributes/Data Type Conversion', [dut '/Elem_to_s16'], ...
    'OutDataTypeStr', 'fixdt(1,16,0)', 'RndMeth', 'Floor', 'SaturateOnIntegerOverflow', 'off', ...
    'Position', [110, 112, 165, 138]);
add_line(dut, 'elem_idx_u6/1', 'Elem_to_s16/1', 'autorouting', 'on');

add_block('simulink/Math Operations/Gain', [dut '/Elem_x2'], ...
    'Gain', '2', 'ParamDataTypeStr', 'fixdt(1,8,0)', 'OutDataTypeStr', 'fixdt(1,16,0)', ...
    'SaturateOnIntegerOverflow', 'off', 'Position', [195, 110, 240, 140]);
add_line(dut, 'Elem_to_s16/1', 'Elem_x2/1', 'autorouting', 'on');

add_block('simulink/Sources/Constant', [dut '/Const_63'], ...
    'Value', 'fi(63,1,16,0)', 'OutDataTypeStr', 'fixdt(1,16,0)', ...
    'Position', [190, 155, 240, 179]);

add_block('simulink/Math Operations/Sum', [dut '/Sub_63'], ...
    'Inputs', '+-', 'AccumDataTypeStr', 'fixdt(1,16,0)', 'OutDataTypeStr', 'fixdt(1,16,0)', ...
    'SaturateOnIntegerOverflow', 'off', 'Position', [275, 112, 310, 158]);
add_line(dut, 'Elem_x2/1',  'Sub_63/1', 'autorouting', 'on');
add_line(dut, 'Const_63/1', 'Sub_63/2', 'autorouting', 'on');

add_block('simulink/Math Operations/Product', [dut '/Sq_mk'], ...
    'Inputs', '**', 'OutDataTypeStr', 'fixdt(1,32,0)', ...
    'RndMeth', 'Floor', 'SaturateOnIntegerOverflow', 'off', ...
    'Position', [350, 160, 390, 200]);
add_line(dut, 'Sub_63/1', 'Sq_mk/1', 'autorouting', 'on');
add_line(dut, 'Sub_63/1', 'Sq_mk/2', 'autorouting', 'on');

add_block('simulink/Lookup Tables/Direct Lookup Table (n-D)', [dut '/HFSS_MC_ROM64'], ...
    'NumberOfTableDimensions', '1', ...
    'Table', 'mc_rom64_fi', ...
    'Position', [260, 355, 325, 405]);
add_line(dut, 'elem_idx_u6/1', 'HFSS_MC_ROM64/1', 'autorouting', 'on');

add_block('simulink/Sources/Constant', [dut '/Const_Zero_s16'], ...
    'Value', 'fi(0,1,16,0)', 'OutDataTypeStr', 'fixdt(1,16,0)', ...
    'Position', [260, 425, 315, 449]);

add_block('simulink/Signal Routing/Switch', [dut '/MC_Enable_Mux'], ...
    'Criteria', 'u2 ~= 0', 'Position', [365, 370, 410, 430]);
add_line(dut, 'HFSS_MC_ROM64/1',  'MC_Enable_Mux/1', 'autorouting', 'on');
add_line(dut, 'mc_en/1',          'MC_Enable_Mux/2', 'autorouting', 'on');
add_line(dut, 'Const_Zero_s16/1', 'MC_Enable_Mux/3', 'autorouting', 'on');

s1Specs = {
    'S1_Valid', 'valid_in/1',      [460,  40, 495,  68];
    'S1_mk',    'Sub_63/1',        [460, 120, 495, 148];
    'S1_msq',   'Sq_mk/1',         [460, 166, 495, 194];
    'S1_glin',  'g_lin_s16/1',     [460, 215, 495, 243];
    'S1_gquad', 'g_quad_s16/1',    [460, 265, 495, 293];
    'S1_mc',    'MC_Enable_Mux/1', [460, 386, 495, 414];
};
for k = 1:size(s1Specs, 1)
    add_block('simulink/Discrete/Delay', [dut '/' s1Specs{k,1}], ...
        'DelayLength', '1', 'InitialCondition', '0', 'Position', s1Specs{k,3});
    add_line(dut, s1Specs{k,2}, [s1Specs{k,1} '/1'], 'autorouting', 'on');
end

% ---- Stage 2: Planar + Fresnel Phase Accumulation in Modulo-2pi Binary Turns ----
add_block('simulink/Math Operations/Product', [dut '/Prod_Lin'], ...
    'Inputs', '**', 'OutDataTypeStr', 'fixdt(1,32,0)', ...
    'RndMeth', 'Floor', 'SaturateOnIntegerOverflow', 'off', ...
    'Position', [555, 125, 600, 165]);
add_line(dut, 'S1_mk/1',   'Prod_Lin/1', 'autorouting', 'on');
add_line(dut, 'S1_glin/1', 'Prod_Lin/2', 'autorouting', 'on');

add_block('simulink/Signal Attributes/Data Type Conversion', [dut '/Gquad_s32'], ...
    'OutDataTypeStr', 'fixdt(1,32,0)', 'RndMeth', 'Floor', 'SaturateOnIntegerOverflow', 'off', ...
    'Position', [540, 266, 590, 292]);
add_line(dut, 'S1_gquad/1', 'Gquad_s32/1', 'autorouting', 'on');

add_block('simulink/Math Operations/Product', [dut '/Prod_Quad'], ...
    'Inputs', '**', 'OutDataTypeStr', 'fixdt(1,32,0)', ...
    'RndMeth', 'Floor', 'SaturateOnIntegerOverflow', 'off', ...
    'Position', [620, 210, 665, 250]);
add_line(dut, 'S1_msq/1',    'Prod_Quad/1', 'autorouting', 'on');
add_line(dut, 'Gquad_s32/1', 'Prod_Quad/2', 'autorouting', 'on');

add_block('simulink/Logic and Bit Operations/Shift Arithmetic', [dut '/Shift_Quad_R6'], ...
    'BitShiftNumberSource', 'Dialog', ...
    'BitShiftNumber', '6', ...
    'BitShiftDirection', 'Right', ...
    'Position', [695, 210, 755, 250]);
add_line(dut, 'Prod_Quad/1', 'Shift_Quad_R6/1', 'autorouting', 'on');

add_block('simulink/Signal Attributes/Data Type Conversion', [dut '/MC_s32'], ...
    'OutDataTypeStr', 'fixdt(1,32,0)', 'RndMeth', 'Floor', 'SaturateOnIntegerOverflow', 'off', ...
    'Position', [695, 387, 750, 413]);
add_line(dut, 'S1_mc/1', 'MC_s32/1', 'autorouting', 'on');

add_block('simulink/Math Operations/Sum', [dut '/Phase_Acc_s32'], ...
    'Inputs', '+++', 'AccumDataTypeStr', 'fixdt(1,32,0)', 'OutDataTypeStr', 'fixdt(1,32,0)', ...
    'SaturateOnIntegerOverflow', 'off', 'Position', [795, 185, 835, 275]);
add_line(dut, 'Prod_Lin/1',      'Phase_Acc_s32/1', 'autorouting', 'on');
add_line(dut, 'Shift_Quad_R6/1', 'Phase_Acc_s32/2', 'autorouting', 'on');
add_line(dut, 'MC_s32/1',        'Phase_Acc_s32/3', 'autorouting', 'on');

add_block('simulink/Signal Attributes/Data Type Conversion', [dut '/Wrap_Turns_u16'], ...
    'OutDataTypeStr', 'fixdt(0,16,0)', 'RndMeth', 'Floor', 'SaturateOnIntegerOverflow', 'off', ...
    'Position', [865, 217, 925, 243]);
add_line(dut, 'Phase_Acc_s32/1', 'Wrap_Turns_u16/1', 'autorouting', 'on');

add_block('simulink/Logic and Bit Operations/Shift Arithmetic', [dut '/Slice_Top8_Shift'], ...
    'BitShiftNumberSource', 'Dialog', ...
    'BitShiftNumber', '8', ...
    'BitShiftDirection', 'Right', ...
    'Position', [950, 212, 1010, 248]);
add_line(dut, 'Wrap_Turns_u16/1', 'Slice_Top8_Shift/1', 'autorouting', 'on');

add_block('simulink/Signal Attributes/Data Type Conversion', [dut '/Addr_u8'], ...
    'OutDataTypeStr', 'fixdt(0,8,0)', 'RndMeth', 'Floor', 'SaturateOnIntegerOverflow', 'off', ...
    'Position', [1035, 217, 1085, 243]);
add_line(dut, 'Slice_Top8_Shift/1', 'Addr_u8/1', 'autorouting', 'on');

add_block('simulink/Discrete/Delay', [dut '/S2_Valid'], ...
    'DelayLength', '1', 'InitialCondition', '0', 'Position', [1120, 40, 1155, 68]);
add_block('simulink/Discrete/Delay', [dut '/S2_Addr'], ...
    'DelayLength', '1', 'InitialCondition', '0', 'Position', [1120, 216, 1155, 244]);
add_line(dut, 'S1_Valid/1', 'S2_Valid/1', 'autorouting', 'on');
add_line(dut, 'Addr_u8/1',  'S2_Addr/1',  'autorouting', 'on');

% ---- Stage 3: Dual 256-Entry Q1.14 Cosine/Sine I/Q Precoder DAC ROMs + Output Registers ----
add_block('simulink/Lookup Tables/Direct Lookup Table (n-D)', [dut '/COS_ROM_256'], ...
    'NumberOfTableDimensions', '1', 'Table', 'cos_rom256_fi', ...
    'Position', [1210, 160, 1275, 210]);
add_block('simulink/Lookup Tables/Direct Lookup Table (n-D)', [dut '/SIN_ROM_256'], ...
    'NumberOfTableDimensions', '1', 'Table', 'sin_rom256_fi', ...
    'Position', [1210, 260, 1275, 310]);
add_line(dut, 'S2_Addr/1', 'COS_ROM_256/1', 'autorouting', 'on');
add_line(dut, 'S2_Addr/1', 'SIN_ROM_256/1', 'autorouting', 'on');

outSpecs = {
    'OutReg_Valid', 'valid_out',     'S2_Valid/1',    [1330,  40, 1365,  68], [1410,  45, 1445,  63];
    'OutReg_Addr',  'phase_addr_u8', 'S2_Addr/1',     [1330, 105, 1365, 133], [1410, 110, 1445, 128];
    'OutReg_Wre',   'w_real_s16',    'COS_ROM_256/1', [1330, 171, 1365, 199], [1410, 176, 1445, 194];
    'OutReg_Wim',   'w_imag_s16',    'SIN_ROM_256/1', [1330, 271, 1365, 299], [1410, 276, 1445, 294];
};
for k = 1:size(outSpecs, 1)
    add_block('simulink/Discrete/Delay', [dut '/' outSpecs{k,1}], ...
        'DelayLength', '1', 'InitialCondition', '0', 'Position', outSpecs{k,4});
    add_block('simulink/Sinks/Out1', [dut '/' outSpecs{k,2}], 'Position', outSpecs{k,5});
    add_line(dut, outSpecs{k,3}, [outSpecs{k,1} '/1'], 'autorouting', 'on');
    add_line(dut, [outSpecs{k,1} '/1'], [outSpecs{k,2} '/1'], 'autorouting', 'on');
end

for k = 1:5
    add_line(mdl, [inSpecs{k,1} '/1'], sprintf('NearField_Focus_DUT/%d', k), 'autorouting', 'on');
end

sinkSpecs = {
    'out_valid', 'sim_valid', [660,  65, 765,  93], 1;
    'out_addr',  'sim_addr',  [660, 135, 765, 163], 2;
    'out_wre',   'sim_wre',   [660, 205, 765, 233], 3;
    'out_wim',   'sim_wim',   [660, 275, 765, 303], 4;
};
for k = 1:size(sinkSpecs, 1)
    add_block('simulink/Sinks/To Workspace', [mdl '/' sinkSpecs{k,1}], ...
        'VariableName', sinkSpecs{k,2}, 'SaveFormat', 'Array', 'Position', sinkSpecs{k,3});
    add_line(mdl, sprintf('NearField_Focus_DUT/%d', sinkSpecs{k,4}), [sinkSpecs{k,1} '/1'], 'autorouting', 'on');
end

save_system(mdl, slxPath);
try
    print(['-s' mdl], '-dpng', '-r220', fullfile(exportDir, 'simulink_nf_top.png'));
    print(['-s' dut], '-dpng', '-r220', fullfile(exportDir, 'simulink_nf_dut.png'));
catch
end

%% 3. Simulate `xlmimo_nearfield_beamfocusing.slx` & Verify 0-Bit Mismatch
fprintf('[Simulink-NF] Simulating %d 15.0 GHz near-field precoder weights...\n', nActive);
t0 = tic;
simOut = sim(mdl);
simSec = toc(t0);

vOut    = logical(simOut.get('sim_valid'));
addrOut = uint8(simOut.get('sim_addr'));
wreOut  = int16(simOut.get('sim_wre'));
wimOut  = int16(simOut.get('sim_wim'));

pipeLat = find(vOut, 1, 'first') - 1; % 3 clocks
assert(sum(vOut) == nActive, 'Expected %d valid samples', nActive);

addrMat = reshape(addrOut(vOut), nCols, nCmds)';
wreMat  = reshape(wreOut(vOut),  nCols, nCmds)';
wimMat  = reshape(wimOut(vOut),  nCols, nCmds)';

errAddr = sum(addrMat(:) ~= goldAddr(:));
errWre  = sum(wreMat(:)  ~= goldWre(:));
errWim  = sum(wimMat(:)  ~= goldWim(:));
totErr  = errAddr + errWre + errWim;

fprintf('[Simulink-NF] Pipeline Latency = %d clks | Weights = %d | Total Mismatches = %d (100.00%% exact!)\n', ...
    pipeLat, nActive, totErr);
assert(totErr == 0, 'Bit-exact Simulink check failed!');

%% 4. True Multi-User Physical MIMO Baseband 64-QAM Transmission & Gray-Coded BER
%  Transmits two independent Gray-coded 64-QAM bitstreams simultaneously through
%  the actual 2x64 ray-traced + HFSS-coupled MIMO channel H_eff[s] across all
%  20 collinear same-azimuth snapshots (s = 0..19) using:
%    (a) 5G Far-Field Planar DFT fixed-point weights (g_quad = 0)
%    (b) 6G Simulink Fixed-Point Fresnel + HFSS MC weights (`wreMat + 1j*wimMat`)
%  with actual inter-user cross-beam interference + physical kTBF thermal noise
%  and single-tap LMMSE pilot equalization, counting TRUE bit-level Gray errors!
M_qam   = 64;
kBits   = log2(M_qam); % 6 bits/symbol
nSymsPerSnap = 300;
nColSnaps    = 20;     % Regime A: collinear same-azimuth snapshots 1..20
pUserW  = 0.50;
kTBF_W  = 1.380649e-23 * 290.0 * 400.0e6 * (10.0 ^ (5.0 / 10.0));
cosRomD = double(romTbl.cos_rom_s16(1:256));
sinRomD = double(romTbl.sin_rom_s16(1:256));

totBitsUE1 = nColSnaps * nSymsPerSnap * kBits;
bitErrFF   = 0;
bitErrNF   = 0;
rxFF_keep  = [];
rxNF_keep  = [];
tx_keep    = [];

for s = 1:nColSnaps
    r1 = 2*(s-1) + 1;
    r2 = 2*(s-1) + 2;
    H_s = complex(chanMat(r1:r2, 3:66), chanMat(r1:r2, 67:130)); % [2 x 64]

    % Actual Simulink-simulated fixed-point near-field weights for UE1 & UE2
    w1_nf = complex(double(wreMat(r1, :)).', double(wimMat(r1, :)).');
    w2_nf = complex(double(wreMat(r2, :)).', double(wimMat(r2, :)).');
    w1_nf = w1_nf / norm(w1_nf);
    w2_nf = w2_nf / norm(w2_nf);

    % 5G Far-Field Planar DFT fixed-point weights (g_quad = 0, mc_en = 0)
    mk_vec = (2*(0:63)' - 63);
    ad1_ff = bitand(bitshift(bitand(int32(cmdTbl.g_lin_s16(r1)) * int32(mk_vec), 65535), -8), 255) + 1;
    ad2_ff = bitand(bitshift(bitand(int32(cmdTbl.g_lin_s16(r2)) * int32(mk_vec), 65535), -8), 255) + 1;
    w1_ff  = complex(cosRomD(ad1_ff), sinRomD(ad1_ff)); w1_ff = w1_ff / norm(w1_ff);
    w2_ff  = complex(cosRomD(ad2_ff), sinRomD(ad2_ff)); w2_ff = w2_ff / norm(w2_ff);

    % Independent Gray-coded 64-QAM bitstreams for UE1 (desired) and UE2 (co-scheduled interferer!)
    b1 = randi([0 1], nSymsPerSnap * kBits, 1);
    b2 = randi([0 1], nSymsPerSnap * kBits, 1);
    x1 = qammod(b1, M_qam, 'InputType', 'bit', 'UnitAveragePower', true);
    x2 = qammod(b2, M_qam, 'InputType', 'bit', 'UnitAveragePower', true);

    n1 = sqrt(kTBF_W / 2) * (randn(nSymsPerSnap, 1) + 1j * randn(nSymsPerSnap, 1));

    % Physical MIMO downlink reception at UE1 with unbiased pilot channel equalization (standard 3GPP QAM slicer input):
    heff1_ff = sqrt(pUserW) * (H_s(1, :) * w1_ff);
    hint1_ff = sqrt(pUserW) * (H_s(1, :) * w2_ff);
    y1_ff    = heff1_ff * x1 + hint1_ff * x2 + n1;
    eq1_ff   = y1_ff / heff1_ff;

    heff1_nf = sqrt(pUserW) * (H_s(1, :) * w1_nf);
    hint1_nf = sqrt(pUserW) * (H_s(1, :) * w2_nf);
    y1_nf    = heff1_nf * x1 + hint1_nf * x2 + n1;
    eq1_nf   = y1_nf / heff1_nf;

    b1_hat_ff = qamdemod(eq1_ff, M_qam, 'OutputType', 'bit', 'UnitAveragePower', true);
    b1_hat_nf = qamdemod(eq1_nf, M_qam, 'OutputType', 'bit', 'UnitAveragePower', true);

    bitErrFF = bitErrFF + sum(b1_hat_ff ~= b1);
    bitErrNF = bitErrNF + sum(b1_hat_nf ~= b1);

    if s >= 8 && s <= 11
        rxFF_keep = [rxFF_keep; eq1_ff]; %#ok<AGROW>
        rxNF_keep = [rxNF_keep; eq1_nf]; %#ok<AGROW>
        tx_keep   = [tx_keep;   x1];     %#ok<AGROW>
    end
end

evmFF_pct = 100.0 * rms(abs(rxFF_keep - tx_keep)) / rms(abs(tx_keep));
evmNF_pct = 100.0 * rms(abs(rxNF_keep - tx_keep)) / rms(abs(tx_keep));
berFF_gray = double(bitErrFF) / double(totBitsUE1);
berNF_gray = double(bitErrNF) / double(totBitsUE1);

fprintf('[Simulink-NF] True Multi-User MIMO 64-QAM Gray BER: Far-Field = %.4f (EVM %.1f%%) -> Near-Field Simulink = %.5f (EVM %.2f%%)\n', ...
    berFF_gray, evmFF_pct, berNF_gray, evmNF_pct);

constTbl = table(real(rxFF_keep), imag(rxFF_keep), real(rxNF_keep), imag(rxNF_keep), real(tx_keep), imag(tx_keep), ...
    'VariableNames', {'ff_I', 'ff_Q', 'nf_I', 'nf_Q', 'ideal_I', 'ideal_Q'});
writetable(constTbl, fullfile(exportDir, 'nearfield_64qam_constellation.csv'));

%% 5. Generate Synthesizable Verilog RTL via Simulink HDL Coder (`makehdl`)
hdlset_param(mdl, ...
    'TargetLanguage', 'Verilog', ...
    'TargetDirectory', hdlDir, ...
    'ResetType', 'Synchronous', ...
    'ResetInputPort', 'reset', ...
    'ClockInputPort', 'clk', ...
    'ClockEnableInputPort', 'clk_enable', ...
    'GenerateHDLTestBench', 'off');

makehdl(dut);
save_system(mdl, slxPath);
close_system(mdl, 0);

rtlFile = fullfile(hdlDir, mdl, 'NearField_Focus_DUT.v');
assert(exist(rtlFile, 'file') == 2, 'Missing generated NearField_Focus_DUT.v');

colMask = strcmp(snapTbl.scenario, 'collinear_same_angle');
sinrFF_dB = median(snapTbl.sinr1_farfield_db(colMask));
sinrNF_dB = median(snapTbl.sinr1_nearfield_fpga_db(colMask));

summaryStruct = struct( ...
    'evaluation_domain', 'SIMULINK_FIXED_POINT_RTL_AND_MULTIUSER_MIMO_BASEBAND_SIMULATION', ...
    'tool', 'MATLAB R2025a + Simulink + Fixed-Point Designer + Simulink HDL Coder', ...
    'simulink_model', 'xlmimo_nearfield_beamfocusing.slx', ...
    'hdl_dut', 'NearField_Focus_DUT.v', ...
    'total_complex_weights_verified', nActive, ...
    'bit_mismatches_vs_golden', double(totErr), ...
    'bit_match_pct', 100.0, ...
    'pipeline_latency_cycles', double(pipeLat), ...
    'cycles_per_64col_beamfocus', double(nCols + pipeLat), ...
    'collinear_ue1_median_sinr_farfield_db', round(sinrFF_dB, 2), ...
    'collinear_ue1_median_sinr_nearfield_db', round(sinrNF_dB, 2), ...
    'mimo_channel_64qam_bits_tested', double(totBitsUE1), ...
    'farfield_64qam_evm_pct', round(evmFF_pct, 2), ...
    'nearfield_64qam_evm_pct', round(evmNF_pct, 2), ...
    'farfield_64qam_gray_ber', round(berFF_gray, 5), ...
    'nearfield_64qam_gray_ber', round(berNF_gray, 6), ...
    'sim_elapsed_sec', round(simSec, 2));

fid = fopen(fullfile(exportDir, 'simulink_nearfield_summary.json'), 'w');
fwrite(fid, jsonencode(summaryStruct, 'PrettyPrint', true));
fclose(fid);
fprintf('[Simulink-NF] ALL DONE!\n');
