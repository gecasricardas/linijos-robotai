package com.example.rglinijajava;

import android.Manifest;
import android.app.AlertDialog;
import android.bluetooth.BluetoothAdapter;
import android.bluetooth.BluetoothDevice;
import android.bluetooth.BluetoothSocket;
import android.content.SharedPreferences;
import android.content.pm.PackageManager;
import android.os.Bundle;
import android.os.Handler;
import android.text.Editable;
import android.text.InputType;
import android.text.TextWatcher;
import android.util.TypedValue;
import android.util.Log;
import android.view.View;
import android.view.ViewGroup;
import android.widget.*;
import androidx.annotation.NonNull;
import androidx.appcompat.app.AppCompatActivity;
import androidx.core.app.ActivityCompat;
import androidx.core.content.ContextCompat;
import com.google.android.material.button.MaterialButtonToggleGroup;
import com.google.android.material.slider.Slider;
import com.google.android.material.switchmaterial.SwitchMaterial;
import com.google.android.material.textfield.TextInputEditText;
import com.google.android.material.textfield.TextInputLayout;

import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.Date;
import java.util.Locale;
import java.util.Set;
import java.util.UUID;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

public class MainActivity extends AppCompatActivity {
    private static final String PRESETS_PREFS = "robot_presets";
    private static final String PRESETS_KEY = "presets_json";

    private BluetoothAdapter bluetoothAdapter;
    private BluetoothSocket bluetoothSocket;
    private OutputStream outputStream;
    private InputStream inputStream;
    private final Handler handler = new Handler();
    private final byte[] buffer = new byte[1024];
    private int bufferPosition = 0;
    private volatile boolean listenRunning = false;
    private Button btnBluetooth;
    private TextView[] liveValueViews = new TextView[16];
    private TextView[] minValueViews = new TextView[16];
    private TextView[] maxValueViews = new TextView[16];
    private int robotSensorCount = 14;
    private TextView livePositionView;
    private TextView sensorCountView;
    private TextView robotNameView;
    private TextInputEditText thresholdPctInput;
    private SwitchMaterial dragSwitch;
    private SwitchMaterial outModeSwitch;
    private TextInputEditText outTimeInput;
    private TextInputEditText dragStartDelayInput;
    private SwitchMaterial steerInvertSwitch;
    // OUTREACT parametrai (leila_multi_eva_4809_outreact)
    private MaterialButtonToggleGroup outReactGroup;
    private TextInputEditText outActMsInput;
    private TextInputEditText outRevSpeedInput;
    private TextInputEditText straightMsInput;
    private TextInputEditText straightErrInput;
    private MaterialButtonToggleGroup profileToggleGroup;
    private String selectedProfile = "ADV";
    private TextView calibrationStatus;
    private ProgressBar calibrationProgress;
    private View calibrationStatusContainer;
    private boolean motorTestRunning = false;
    private boolean edfTestRunning = false;
    private final Runnable sendParamsDuringTestRunnable = () -> {
        if (motorTestRunning || edfTestRunning) {
            sendAllParameters();
        }
    };
    private boolean robotHasEdf = true;
    private String robotId = "";
    private String robotDriveType = "BRUSHED";
    private Button motorTestBtn;
    private Button edfTestBtn;
    private TextView currentPresetLabel;
    private TextView currentPresetMeta;
    private Button presetsBtn;
    private Button presetSaveNewBtn;
    private Button presetUpdateBtn;
    private String currentPresetId = null;
    private boolean suppressUiActions = false;

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        // v2 maketas tamsus – visada naudoti tamsųjį režimą, kad tekstas matytųsi
        androidx.appcompat.app.AppCompatDelegate.setDefaultNightMode(androidx.appcompat.app.AppCompatDelegate.MODE_NIGHT_YES);
        super.onCreate(savedInstanceState);
        setContentView(R.layout.activity_main_v2);

        bluetoothAdapter = BluetoothAdapter.getDefaultAdapter();

        // Mygtukai
        btnBluetooth = findViewById(R.id.bluetoothbtn);
        Button btnSet = findViewById(R.id.setbtn);
        Button btnGet = findViewById(R.id.getbtn);
        Button btnStart = findViewById(R.id.startbtn);
        Button btnStop = findViewById(R.id.stopbtn);
        motorTestBtn = findViewById(R.id.motor_test_btn);
        edfTestBtn = findViewById(R.id.edf_test_btn);
        presetsBtn = findViewById(R.id.presets_btn);
        // SAVE AS NEW ir UPDATE PRESET dabar yra ⋮ meniu (preset_menu_btn)
        presetSaveNewBtn = null;
        presetUpdateBtn = null;
        Button btnCalibrate = findViewById(R.id.calibrate_button);
        Button btnSave = findViewById(R.id.save_calibration_button);
        SwitchMaterial liveSwitch = findViewById(R.id.live_switch);
        dragSwitch = findViewById(R.id.drag_switch);
        outModeSwitch = findViewById(R.id.out_mode_switch);
        TextView sensorReadingsHeader = findViewById(R.id.sensor_readings_header);
        LinearLayout sensorDetailsLayout = findViewById(R.id.sensor_details_layout);
        livePositionView = findViewById(R.id.live_position);
        sensorCountView = findViewById(R.id.sensor_count);
        robotNameView = findViewById(R.id.robot_name);
        thresholdPctInput = findViewById(R.id.threshold_pct_input);
        outTimeInput = findViewById(R.id.out_time_input);
        dragStartDelayInput = findViewById(R.id.drag_start_delay_input);
        steerInvertSwitch = findViewById(R.id.steer_invert_switch);
        outReactGroup = findViewById(R.id.out_react_group);
        outActMsInput = findViewById(R.id.out_act_ms_input);
        outRevSpeedInput = findViewById(R.id.out_rev_speed_input);
        straightMsInput = findViewById(R.id.straight_ms_input);
        straightErrInput = findViewById(R.id.straight_err_input);
        setOutReactMode(0);
        profileToggleGroup = findViewById(R.id.profile_toggle_group);
        calibrationStatus = findViewById(R.id.calibration_status);
        calibrationProgress = findViewById(R.id.calibration_progress);
        calibrationStatusContainer = findViewById(R.id.calibration_status_container);
        currentPresetLabel = findViewById(R.id.current_preset_label);
        currentPresetMeta = findViewById(R.id.current_preset_meta);
        updateRobotNameLabel();
        applyRobotCapabilities();
        updateDragStartDelayUi();
        refreshCurrentPresetUi();
        updateConnectionState(false, null);

        // Live sensorių reikšmės
        for (int i = 0; i < 16; i++) {
            int resID = getResources().getIdentifier("liveValue" + (i + 1), "id", getPackageName());
            liveValueViews[i] = findViewById(resID);
            resID = getResources().getIdentifier("minValue" + (i + 1), "id", getPackageName());
            minValueViews[i] = findViewById(resID);
            resID = getResources().getIdentifier("maxValue" + (i + 1), "id", getPackageName());
            maxValueViews[i] = findViewById(resID);
        }
        applySensorCountUI();
        if (sensorCountView != null) {
            sensorCountView.setText("S: " + robotSensorCount);
        }

        // Parametrų blokai
        setupParamBlock(findViewById(R.id.kpBlock), false);
        setupParamBlock(findViewById(R.id.rpBlock), true);
        setupParamBlock(findViewById(R.id.kdBlock), false);
        setupParamBlock(findViewById(R.id.sloBlock), true);
        setupParamBlock(findViewById(R.id.korBlock), true);
        setupParamBlock(findViewById(R.id.gBlock), true);
        setupParamBlock(findViewById(R.id.gpBlock), true);
        setupParamBlock(findViewById(R.id.edfBlock), true);
        setupProfileUi();

        btnBluetooth.setOnClickListener(view -> connectBluetooth());
        btnStart.setOnClickListener(view -> {
            sendCommand("START");
            motorTestRunning = false;
            edfTestRunning = false;
            updateTestButtons();
            liveSwitch.setChecked(false);
            liveSwitch.setEnabled(false);
            dragSwitch.setEnabled(false);
        });
        btnStop.setOnClickListener(view -> {
            sendCommand("STOP");
            motorTestRunning = false;
            edfTestRunning = false;
            updateTestButtons();
            liveSwitch.setChecked(false);
            liveSwitch.setEnabled(true);
            dragSwitch.setEnabled(true);
        });
        motorTestBtn.setOnClickListener(view -> {
            if (!motorTestRunning) {
                edfTestRunning = false;
                sendAllParameters();
                sendCommand("EDFTEST_OFF");
                sendCommand("MTEST_ON");
                motorTestRunning = true;
            } else {
                sendCommand("MTEST_OFF");
                motorTestRunning = false;
            }
            updateTestButtons();
        });
        edfTestBtn.setOnClickListener(view -> {
            if (!robotHasEdf) {
                Toast.makeText(this, "This robot has no EDF", Toast.LENGTH_SHORT).show();
                return;
            }
            if (!edfTestRunning) {
                motorTestRunning = false;
                sendAllParameters();
                sendCommand("MTEST_OFF");
                sendCommand("EDFTEST_ON");
                edfTestRunning = true;
            } else {
                sendCommand("EDFTEST_OFF");
                edfTestRunning = false;
            }
            updateTestButtons();
        });
        btnGet.setOnClickListener(view -> {
            sendCommand("GV");
            liveSwitch.setChecked(false);
        });
        btnSet.setOnClickListener(view -> {
            sendAllParameters();
            sendCommand("SET");
            liveSwitch.setChecked(false);
        });
        btnCalibrate.setOnClickListener(view -> {
            sendCommand("CALIBRATE");
            if (sensorDetailsLayout.getVisibility() != View.VISIBLE) {
                sensorDetailsLayout.setVisibility(View.VISIBLE);
                sensorReadingsHeader.setCompoundDrawablesRelativeWithIntrinsicBounds(0, 0, android.R.drawable.arrow_up_float, 0);
            }
            if (calibrationStatusContainer != null) {
                calibrationStatusContainer.setVisibility(View.VISIBLE);
            }
            if (calibrationProgress != null) {
                calibrationProgress.setProgress(0);
            }
            if (calibrationStatus != null) {
                calibrationStatus.setText("Calibration: 0%");
            }
            liveSwitch.setChecked(false);
        });
        btnSave.setOnClickListener(view -> {
            sendCommand("SAVE");
            liveSwitch.setChecked(false);
        });
        liveSwitch.setOnCheckedChangeListener((buttonView, isChecked) -> {
            if(isChecked) {
                sendCommand("LIVE_ON");
            } else {
                sendCommand("LIVE_OFF");
            }
        });
        dragSwitch.setOnCheckedChangeListener((buttonView, isChecked) -> {
            updateDragStartDelayUi();
            if (suppressUiActions) return;
            if (isChecked) {
                sendCommand("DRAG_ON");
            } else {
                sendCommand("DRAG_OFF");
            }
        });
        if (presetsBtn != null) {
            presetsBtn.setOnClickListener(v -> openPresetManager());
        }
        if (presetSaveNewBtn != null) {
            presetSaveNewBtn.setOnClickListener(v -> promptSavePresetAsNew());
        }
        if (presetUpdateBtn != null) {
            presetUpdateBtn.setOnClickListener(v -> updateSelectedPreset());
        }
        View presetMenuBtn = findViewById(R.id.preset_menu_btn);
        if (presetMenuBtn != null) {
            presetMenuBtn.setOnClickListener(v -> {
                PopupMenu menu = new PopupMenu(this, v);
                menu.getMenu().add(0, 1, 0, getString(R.string.btn_save_as_new));
                android.view.MenuItem updateItem = menu.getMenu().add(0, 2, 1, getString(R.string.btn_update_preset));
                updateItem.setEnabled(currentPresetId != null && !currentPresetId.trim().isEmpty());
                menu.setOnMenuItemClickListener(item -> {
                    if (item.getItemId() == 1) {
                        promptSavePresetAsNew();
                        return true;
                    } else if (item.getItemId() == 2) {
                        updateSelectedPreset();
                        return true;
                    }
                    return false;
                });
                menu.show();
            });
        }

        sensorReadingsHeader.setOnClickListener(v -> {
            if (sensorDetailsLayout.getVisibility() == View.VISIBLE) {
                sensorDetailsLayout.setVisibility(View.GONE);
                sensorReadingsHeader.setCompoundDrawablesRelativeWithIntrinsicBounds(0, 0, android.R.drawable.arrow_down_float, 0);
            } else {
                sensorDetailsLayout.setVisibility(View.VISIBLE);
                sensorReadingsHeader.setCompoundDrawablesRelativeWithIntrinsicBounds(0, 0, android.R.drawable.arrow_up_float, 0);
            }
        });
        updateTestButtons();
    }

    private void setupParamBlock(View block, boolean isInteger) {
        TextView label = block.findViewById(R.id.label);
        TextView value = block.findViewById(R.id.value);
        TextInputEditText base = block.findViewById(R.id.base);
        Slider slider = block.findViewById(R.id.slider);
        TextInputLayout baseLayout = block.findViewById(R.id.base_layout);
        
        // Nustatyti initial reikšmę
        value.setText(isInteger ? "0" : "0.0");
        
        // Jei base yra tuščias, nustatys default value
        if (base.getText().toString().isEmpty()) {
            base.setText(isInteger ? "1" : "0.1");
        }

        label.setOnClickListener(v -> {
            if (baseLayout.getVisibility() == View.VISIBLE) {
                baseLayout.setVisibility(View.GONE);
            } else {
                baseLayout.setVisibility(View.VISIBLE);
            }
        });

        slider.addOnChangeListener((slider1, progress, fromUser) -> {
            try {
                // Konvertuoti kablelį į tašką
                String baseStr = base.getText().toString().trim().replace(",", ".");
                if (baseStr.isEmpty()) {
                    base.setText(isInteger ? "1" : "0.1");
                    baseStr = isInteger ? "1" : "0.1";
                }
                
                float baseValue = Float.parseFloat(baseStr);
                
                // Jei baseValue yra 0, naudoti 1
                if (baseValue == 0) {
                    baseValue = 1;
                    base.setText(isInteger ? "1" : "1.0");
                }
                
                if (isInteger) {
                    int result = (int) (baseValue * progress / 100.0);
                    value.setText(String.valueOf(result));
                } else {
                    float result = baseValue * progress / 100.0f;
                    value.setText(String.format("%.6f", result));
                }
            } catch (NumberFormatException e) {
                value.setText(isInteger ? "0" : "0.0");
            }
            if (fromUser) {
                scheduleParameterSendDuringTest();
            }
        });

        // Kai keičia base reikšmę - atnaujinti value
        TextInputEditText baseEdit = block.findViewById(R.id.base);
        if (baseEdit != null) {
            baseEdit.addTextChangedListener(new TextWatcher() {
                @Override
                public void beforeTextChanged(CharSequence s, int start, int count, int after) {}

                @Override
                public void onTextChanged(CharSequence s, int start, int before, int count) {
                    try {
                        String baseStr = s.toString().trim().replace(",", ".");
                        if (baseStr.isEmpty()) return;
                        
                        float baseValue = Float.parseFloat(baseStr);
                        if (baseValue == 0) baseValue = 1;
                        
                        float sliderProgress = slider.getValue();
                        if (isInteger) {
                            int result = (int) (baseValue * sliderProgress / 100.0);
                            value.setText(String.valueOf(result));
                        } else {
                            float result = baseValue * sliderProgress / 100.0f;
                            value.setText(String.format("%.6f", result));
                        }
                        scheduleParameterSendDuringTest();
                    } catch (NumberFormatException e) {
                        // Ignoruoti
                    }
                }

                @Override
                public void afterTextChanged(Editable s) {}
            });
        }
    }

    private void scheduleParameterSendDuringTest() {
        if (!motorTestRunning && !edfTestRunning) return;
        handler.removeCallbacks(sendParamsDuringTestRunnable);
        handler.postDelayed(sendParamsDuringTestRunnable, 200);
    }

    private void updateConnectionState(boolean connected, String deviceName) {
        if (btnBluetooth != null) {
            if (connected && deviceName != null) {
                btnBluetooth.setText(deviceName);
            } else {
                btnBluetooth.setText("BT");
            }
            if (btnBluetooth instanceof com.google.android.material.button.MaterialButton) {
                com.google.android.material.button.MaterialButton bt =
                        (com.google.android.material.button.MaterialButton) btnBluetooth;
                int accent = connected ? 0xFF4CAF50 : 0xFF9FB0CC;
                bt.setIconTint(android.content.res.ColorStateList.valueOf(accent));
                bt.setStrokeColor(android.content.res.ColorStateList.valueOf(connected ? 0xFF2A8F52 : 0xFF2F4468));
                bt.setTextColor(connected ? 0xFFDFF5E1 : 0xFFDCE7FF);
            }
        }
    }

    private void connectBluetooth() {
        if (ContextCompat.checkSelfPermission(this, Manifest.permission.BLUETOOTH_CONNECT) != PackageManager.PERMISSION_GRANTED) {
            ActivityCompat.requestPermissions(this, new String[]{Manifest.permission.BLUETOOTH_CONNECT}, 1001);
            return;
        }

        if (bluetoothAdapter == null || !bluetoothAdapter.isEnabled()) {
            Toast.makeText(this, "Turn on Bluetooth", Toast.LENGTH_SHORT).show();
            return;
        }

        Set<BluetoothDevice> pairedDevices = bluetoothAdapter.getBondedDevices();
        if (pairedDevices.size() == 0) {
            Toast.makeText(this, "No paired devices", Toast.LENGTH_SHORT).show();
            return;
        }

        String[] names = new String[pairedDevices.size()];
        final BluetoothDevice[] devices = pairedDevices.toArray(new BluetoothDevice[0]);

        for (int i = 0; i < devices.length; i++) {
            names[i] = devices[i].getName() + "\n" + devices[i].getAddress();
        }

        AlertDialog.Builder builder = new AlertDialog.Builder(this);
        builder.setTitle("Select device");
        builder.setItems(names, (dialog, which) -> {
            BluetoothDevice device = devices[which];
            BluetoothSocket socket;
            try {
                socket = device.createRfcommSocketToServiceRecord(
                        UUID.fromString("00001101-0000-1000-8000-00805F9B34FB"));
            } catch (IOException e) {
                Log.e("BluetoothError", "Socket creation error", e);
                Toast.makeText(this, "Failed to create socket", Toast.LENGTH_SHORT).show();
                return;
            }
            bluetoothSocket = socket;
            new Thread(() -> {
                try {
                    socket.connect();
                    runOnUiThread(() -> {
                        try {
                            outputStream = socket.getOutputStream();
                            inputStream = socket.getInputStream();
                        } catch (IOException e) {
                            Log.e("BluetoothError", "Stream error", e);
                            return;
                        }
                        robotId = "";
                        robotDriveType = "BRUSHED";
                        updateRobotNameLabel();
                        applyRobotCapabilities();
                        updateConnectionState(true, device.getName());
                        startListening();
                        sendCommand("GV");
                        Toast.makeText(MainActivity.this, "Connected to " + device.getName(), Toast.LENGTH_SHORT).show();
                    });
                } catch (IOException e) {
                    Log.e("BluetoothError", "Connection error", e);
                    runOnUiThread(() -> Toast.makeText(MainActivity.this, "Failed to connect", Toast.LENGTH_SHORT).show());
                }
            }).start();
        });

        builder.show();
    }

    @Override
    public void onRequestPermissionsResult(int requestCode, @NonNull String[] permissions, @NonNull int[] grantResults) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults);
        if (requestCode == 1001) {
            if (grantResults.length > 0 && grantResults[0] == PackageManager.PERMISSION_GRANTED) {
                connectBluetooth();
            } else {
                Toast.makeText(this, "Bluetooth permission denied", Toast.LENGTH_SHORT).show();
            }
        }
    }

    private void sendCommand(String command) {
        if (outputStream != null) {
            try {
                outputStream.write((command + ";").getBytes());
                Log.d("SendCommand", "Sent: " + command);
            } catch (IOException e) {
                Log.e("BluetoothError", "Bluetooth I/O error", e);
                Toast.makeText(this, "Failed to send: " + command, Toast.LENGTH_SHORT).show();
            }
        } else {
            Toast.makeText(this, "Bluetooth not connected", Toast.LENGTH_SHORT).show();
        }
    }

    private void sendAllParameters() {
        sendCommand("MODE:" + selectedProfile);
        sendParamFromBlock(findViewById(R.id.kpBlock), "KP", "KPBASE", false);
        sendParamFromBlock(findViewById(R.id.kdBlock), "KD", "KDBASE", false);
        sendParamFromBlock(findViewById(R.id.rpBlock), "RP", "RPBASE", true);
        sendParamFromBlock(findViewById(R.id.sloBlock), "SLO", "SLOBASE", true);
        sendParamFromBlock(findViewById(R.id.korBlock), "KOR", "KORBASE", true);
        sendParamFromBlock(findViewById(R.id.gBlock), "G", "GBASE", true);
        sendParamFromBlock(findViewById(R.id.gpBlock), "GP", "GPBASE", true);
        if (robotHasEdf) {
            sendParamFromBlock(findViewById(R.id.edfBlock), "EDF", "EDFBASE", true);
        } else {
            sendCommand("EDFBASE:0");
            sendCommand("EDFSLIDER:0");
        }
        sendSensorParams();
    }

    private void sendParamFromBlock(View block, String name, String baseName, boolean isInteger) {
        TextInputEditText base = block.findViewById(R.id.base);
        Slider slider = block.findViewById(R.id.slider);
        try {
            // Konvertuoti kablelį į tašką (locale apsauga)
            String baseStr = base.getText().toString().replace(",", ".");
            float baseVal = Float.parseFloat(baseStr);
            int sliderPercent = Math.round(slider.getValue());
            
            // Siunčiame TIK bazinę reikšmę ir slider padėtį
            if (isInteger) {
                sendCommand(baseName + ":" + ((int)baseVal));
                sendCommand(name + "SLIDER:" + sliderPercent);
            } else {
                sendCommand(baseName + ":" + String.format("%.6f", baseVal).replace(",", "."));
                sendCommand(name + "SLIDER:" + sliderPercent);
            }
        } catch (NumberFormatException e) {
            Toast.makeText(this, "Invalid value: " + name, Toast.LENGTH_SHORT).show();
        }
    }

    private void sendSensorParams() {
        try {
            if (thresholdPctInput != null) {
                String s = thresholdPctInput.getText() == null ? "" : thresholdPctInput.getText().toString().trim();
                if (!s.isEmpty()) {
                    int v = Integer.parseInt(s);
                    v = Math.max(0, Math.min(100, v));
                    sendCommand("THPCT:" + v);
                }
            }
            if (outModeSwitch != null) {
                sendCommand("OUTMODE:" + (outModeSwitch.isChecked() ? 1 : 0));
            }
            if (outTimeInput != null) {
                String t = outTimeInput.getText() == null ? "" : outTimeInput.getText().toString().trim();
                if (!t.isEmpty()) {
                    int ms = Integer.parseInt(t);
                    ms = Math.max(0, Math.min(5000, ms));
                    sendCommand("OUTTIME:" + ms);
                }
            }
            if (dragStartDelayInput != null) {
                String t = dragStartDelayInput.getText() == null ? "" : dragStartDelayInput.getText().toString().trim();
                if (!t.isEmpty()) {
                    int ms = Integer.parseInt(t);
                    ms = Math.max(0, Math.min(10000, ms));
                    sendCommand("DRAGSTART:" + ms);
                }
            }
            if (steerInvertSwitch != null) {
                sendCommand("STEERINV:" + (steerInvertSwitch.isChecked() ? 1 : 0));
            }
            if (outReactGroup != null) {
                sendCommand("OUTREACT:" + getOutReactMode());
            }
            sendClampedInt(outActMsInput, "OUTACTMS", 0, 1000);
            sendClampedInt(outRevSpeedInput, "OUTREVSPEED", 0, 255);
            sendClampedInt(straightMsInput, "STRAIGHTMS", 0, 2000);
            sendClampedInt(straightErrInput, "STRAIGHTERR", 0, 6500);
        } catch (NumberFormatException e) {
            Toast.makeText(this, "Invalid sensor param format", Toast.LENGTH_SHORT).show();
        }
    }

    private void startListening() {
        listenRunning = true;
        new Thread(() -> {
            while (listenRunning) {
                try {
                    if (inputStream == null) break;
                    
                    int bytes = inputStream.read(buffer, bufferPosition, buffer.length - bufferPosition);
                    if (bytes > 0) {
                        bufferPosition += bytes;
                        
                        // Saugiklis nuo buffer overflow
                        if (bufferPosition > buffer.length - 100) {
                            Log.w("BluetoothListener", "Buffer almost full, clearing");
                            handler.post(() -> Toast.makeText(MainActivity.this, "Buffer overflow", Toast.LENGTH_SHORT).show());
                            bufferPosition = 0;
                            continue;
                        }
                        
                        int endIndex = findMessageEnd(buffer, bufferPosition);
                        while (endIndex != -1) {
                            try {
                                // žinutė be „;“ gale (robotas siunčia KEY:VALUE;)
                                String message = new String(buffer, 0, endIndex - 1).trim();
                                System.arraycopy(buffer, endIndex, buffer, 0, bufferPosition - endIndex);
                                bufferPosition -= endIndex;
                                
                                if (!message.isEmpty()) {
                                    Log.d("BluetoothListener", "Received message: " + message);
                                    handler.post(() -> processReceivedMessage(message));
                                }
                                
                                endIndex = findMessageEnd(buffer, bufferPosition);
                            } catch (Exception e) {
                                Log.e("BluetoothListener", "Message processing error", e);
                                handler.post(() -> Toast.makeText(MainActivity.this, "Message processing error: " + e.getMessage(), Toast.LENGTH_SHORT).show());
                                bufferPosition = 0;
                                break;
                            }
                        }
                    }
                } catch (IOException e) {
                    Log.e("BluetoothListener", "Bluetooth connection closed", e);
                    handler.post(() -> {
                        updateConnectionState(false, null);
                        Toast.makeText(MainActivity.this, "Bluetooth connection lost", Toast.LENGTH_SHORT).show();
                    });
                    break;
                } catch (Exception e) {
                    Log.e("BluetoothListener", "Unexpected error", e);
                    handler.post(() -> Toast.makeText(MainActivity.this, "Error: " + e.getMessage(), Toast.LENGTH_SHORT).show());
                    break;
                }
            }
            listenRunning = false;
        }).start();
    }

    private int findMessageEnd(byte[] buffer, int length) {
        for (int i = 0; i < length; i++) {
            if (buffer[i] == ';') return i + 1;
        }
        return -1;
    }

    private void processReceivedMessage(String message) {
        try {
            if (message.isEmpty()) return;

            if (message.startsWith("CAL:")) {
                handleCalibrationMessage(message);
                return;
            }

            if (message.startsWith("OK:")) {
                Log.d("RobotAck", message);
                return;
            }

            if (message.startsWith("LIVE:")) {
                try {
                    String[] parts = message.split("POS:");
                    String sensors = parts[0].substring(5);
                    String[] sensorValues = sensors.trim().split("\\s+");
                    updateSensorColumn(liveValueViews, sensorValues);
                    if (parts.length > 1 && livePositionView != null) {
                        livePositionView.setText("POS: " + parts[1].trim());
                    }
                } catch (Exception e) {
                    Log.e("LIVE", "LIVE duomenų klaida: " + message, e);
                }
            } else if (message.startsWith("MIN:")) {
                try {
                    String[] sensorValues = message.substring(4).trim().split("\\s+");
                    findViewById(R.id.minValuesGrid).setVisibility(View.VISIBLE);
                    findViewById(R.id.min_values_label).setVisibility(View.VISIBLE);
                    updateSensorColumn(minValueViews, sensorValues);
                } catch (Exception e) {
                    Log.e("MIN", "MIN duomenų klaida: " + message, e);
                }
            } else if (message.startsWith("MAX:")) {
                try {
                    String[] sensorValues = message.substring(4).trim().split("\\s+");
                    findViewById(R.id.maxValuesGrid).setVisibility(View.VISIBLE);
                    findViewById(R.id.max_values_label).setVisibility(View.VISIBLE);
                    updateSensorColumn(maxValueViews, sensorValues);
                } catch (Exception e) {
                    Log.e("MAX", "MAX duomenų klaida: " + message, e);
                }
            } else if (message.contains(":")) {
                String[] kv = message.split(":");
                if (kv.length != 2) return;
                String key = kv[0].trim();
                String valueStr = kv[1].trim();

                try {
                    switch (key) {
                        case "KPBASE": case "KDBASE":
                            float baseVal = Float.parseFloat(valueStr);
                            baseVal = Math.max(0, Math.min(100, baseVal));
                            updateBaseValue(getId(key.replace("BASE", "")), baseVal);
                            break;
                        case "RPBASE": case "SLOBASE": case "KORBASE":
                        case "GBASE": case "GPBASE": case "EDFBASE":
                            float baseVal2 = Float.parseFloat(valueStr);
                            if (key.equals("SLOBASE")) {
                                baseVal2 = Math.max(0, Math.min(100, baseVal2));
                            } else if (key.equals("RPBASE")) {
                                baseVal2 = Math.max(0, Math.min(600, baseVal2));
                            } else if (key.equals("KORBASE")) {
                                baseVal2 = Math.max(0, Math.min(6500, baseVal2));
                            } else {
                                baseVal2 = Math.max(0, Math.min(255, baseVal2));
                            }
                            updateBaseIntValue(getId(key.replace("BASE", "")), (int) baseVal2);
                            break;
                        case "KPSLIDER": case "KDSLIDER":
                            int sliderVal = Integer.parseInt(valueStr);
                            sliderVal = Math.max(0, Math.min(100, sliderVal));
                            updateSliderValue(getId(key.replace("SLIDER", "")), sliderVal, false);
                            break;
                        case "RPSLIDER": case "SLOSLIDER": case "KORSLIDER":
                        case "GSLIDER": case "GPSLIDER": case "EDFSLIDER":
                            int sliderVal2 = Integer.parseInt(valueStr);
                            sliderVal2 = Math.max(0, Math.min(100, sliderVal2));
                            updateSliderValue(getId(key.replace("SLIDER", "")), sliderVal2, true);
                            break;
                        case "SC":
                            int sc = Integer.parseInt(valueStr);
                            robotSensorCount = Math.max(1, Math.min(16, sc));
                            applySensorCountUI();
                            if (sensorCountView != null) {
                                sensorCountView.setText("S: " + robotSensorCount);
                            }
                            break;
                        case "MODE":
                            String mode = valueStr.trim().toUpperCase(Locale.ROOT);
                            if ("BASIC".equals(mode)) {
                                selectedProfile = "BASIC";
                                if (profileToggleGroup != null) profileToggleGroup.check(R.id.profile_basic_btn);
                            } else {
                                selectedProfile = "ADV";
                                if (profileToggleGroup != null) profileToggleGroup.check(R.id.profile_adv_btn);
                            }
                            applyProfileUi();
                            break;
                        case "HAS_EDF":
                            robotHasEdf = !"0".equals(valueStr);
                            applyRobotCapabilities();
                            break;
                        case "DRIVE":
                            robotDriveType = valueStr.trim().toUpperCase(Locale.ROOT);
                            applyRobotCapabilities();
                            break;
                        case "ROBOT":
                            robotId = valueStr;
                            updateRobotNameLabel();
                            if (robotId != null) {
                                String robotIdUpper = robotId.toUpperCase(Locale.ROOT);
                                if (robotIdUpper.contains("NO_EDF")) robotHasEdf = false;
                                if (robotIdUpper.contains("BRUSHLESS")) robotDriveType = "BRUSHLESS";
                                applyRobotCapabilities();
                            }
                            break;
                        case "THPCT":
                            if (thresholdPctInput != null) {
                                int v = Math.max(0, Math.min(100, Integer.parseInt(valueStr)));
                                thresholdPctInput.setText(String.valueOf(v));
                            }
                            break;
                        case "OUTMODE":
                            if (outModeSwitch != null) outModeSwitch.setChecked(!"0".equals(valueStr));
                            break;
                        case "OUTTIME":
                            if (outTimeInput != null) {
                                int ms = Math.max(0, Math.min(5000, Integer.parseInt(valueStr)));
                                outTimeInput.setText(String.valueOf(ms));
                            }
                            break;
                        case "DRAGSTART":
                            if (dragStartDelayInput != null) {
                                int ms = Math.max(0, Math.min(10000, Integer.parseInt(valueStr)));
                                dragStartDelayInput.setText(String.valueOf(ms));
                            }
                            break;
                        case "STEERINV":
                            if (steerInvertSwitch != null) steerInvertSwitch.setChecked(!"0".equals(valueStr));
                            break;
                        case "OUTREACT":
                            setOutReactMode(Integer.parseInt(valueStr.trim()));
                            break;
                        case "OUTACTMS":
                            setClampedInt(outActMsInput, valueStr, 0, 1000);
                            break;
                        case "OUTREVSPEED":
                            setClampedInt(outRevSpeedInput, valueStr, 0, 255);
                            break;
                        case "STRAIGHTMS":
                            setClampedInt(straightMsInput, valueStr, 0, 2000);
                            break;
                        case "STRAIGHTERR":
                            setClampedInt(straightErrInput, valueStr, 0, 6500);
                            break;
                    }
                } catch (NumberFormatException e) {
                    Log.e("ProcessMessage", "Skaičiaus parsavimo klaida: " + valueStr + " key: " + key, e);
                    Toast.makeText(MainActivity.this, "Parameter error: " + key, Toast.LENGTH_SHORT).show();
                }
            }
        } catch (Exception e) {
            Log.e("ProcessMessage", "Message processing error: " + message, e);
            Toast.makeText(MainActivity.this, "Processing error: " + e.getMessage(), Toast.LENGTH_LONG).show();
        }
    }

    private int getId(String key) {
        switch (key) {
            case "KP": return R.id.kpBlock;
            case "RP": return R.id.rpBlock;
            case "KD": return R.id.kdBlock;
            case "SLO": return R.id.sloBlock;
            case "KOR": return R.id.korBlock;
            case "G": return R.id.gBlock;
            case "GP": return R.id.gpBlock;
            case "EDF": return R.id.edfBlock;
            default: return 0;
        }
    }

    private void updateParamBlock(int blockId, float value) {
        try {
            if (blockId == 0) return;
            View block = findViewById(blockId);
            if (block == null) return;
            TextView valueText = block.findViewById(R.id.value);
            if (valueText != null) {
                valueText.setText(String.format("%.6f", value));
            }
            
            // Atnaujinti base reikšmę
            TextInputEditText base = block.findViewById(R.id.base);
            if (base != null) {
                String formatted = String.format("%.6f", value).replace(".", ",");
                base.setText(formatted);
            }
        } catch (Exception e) {
            Log.e("UpdateParamBlock", "Klaida atnaujinant parametrą", e);
        }
    }

    private void updateParamBlock(int blockId, int value) {
        try {
            if (blockId == 0) return;
            View block = findViewById(blockId);
            if (block == null) return;
            TextView valueText = block.findViewById(R.id.value);
            if (valueText != null) {
                // G, GP, EDF - tik sveiki skaičiai, be dešimtainių
                valueText.setText(String.valueOf(value));
            }
            
            // Atnaujinti base reikšmę
            TextInputEditText base = block.findViewById(R.id.base);
            if (base != null) {
                base.setText(String.valueOf(value));
            }
        } catch (Exception e) {
            Log.e("UpdateParamBlock", "Klaida atnaujinant parametrą", e);
        }
    }

    private void updateSliderValue(int blockId, int sliderPercent, boolean isInteger) {
        try {
            if (blockId == 0) return;
            View block = findViewById(blockId);
            if (block == null) return;
            
            // Atnaujinti slider'io padėtį
            Slider slider = block.findViewById(R.id.slider);
            if (slider != null) {
                slider.setValue(sliderPercent);
            }
            
            // Apskaičiuoti ir atnaujinti rodomą reikšmę: base × slider / 100
            TextInputEditText base = block.findViewById(R.id.base);
            TextView valueText = block.findViewById(R.id.value);
            if (base != null && valueText != null) {
                try {
                    String baseStr = base.getText().toString().replace(",", ".");
                    float baseVal = Float.parseFloat(baseStr);
                    
                    if (isInteger) {
                        int calculatedVal = (int) (baseVal * sliderPercent / 100.0);
                        valueText.setText(String.valueOf(calculatedVal));
                    } else {
                        float calculatedVal = baseVal * sliderPercent / 100.0f;
                        valueText.setText(String.format("%.6f", calculatedVal));
                    }
                } catch (NumberFormatException e) {
                    Log.e("UpdateSliderValue", "Base reikšmės parsavimo klaida", e);
                }
            }
        } catch (Exception e) {
            Log.e("UpdateSliderValue", "Klaida atnaujinant slider", e);
        }
    }

    private void updateBaseValue(int blockId, float baseValue) {
        try {
            if (blockId == 0) return;
            View block = findViewById(blockId);
            if (block == null) return;
            TextInputEditText baseEdit = block.findViewById(R.id.base);
            if (baseEdit != null) {
                // Rodyti su kableliu (locale'o formato)
                String formatted = String.format("%.6f", baseValue).replace(".", ",");
                baseEdit.setText(formatted);
            }
            
            // Atnaujinti ir rodomą reikšmę pagal slider
            Slider slider = block.findViewById(R.id.slider);
            TextView valueText = block.findViewById(R.id.value);
            if (slider != null && valueText != null) {
                float calculatedVal = baseValue * slider.getValue() / 100.0f;
                valueText.setText(String.format("%.6f", calculatedVal));
            }
        } catch (Exception e) {
            Log.e("UpdateBaseValue", "Klaida atnaujinant bazinę reikšmę", e);
        }
    }

    private void updateBaseIntValue(int blockId, int baseValue) {
        try {
            if (blockId == 0) return;
            View block = findViewById(blockId);
            if (block == null) return;
            TextInputEditText baseEdit = block.findViewById(R.id.base);
            if (baseEdit != null) {
                // G, GP, EDF - tik sveiki skaičiai, be dešimtainių
                baseEdit.setText(String.valueOf(baseValue));
            }
            
            // Atnaujinti ir rodomą reikšmę pagal slider
            Slider slider = block.findViewById(R.id.slider);
            TextView valueText = block.findViewById(R.id.value);
            if (slider != null && valueText != null) {
                int calculatedVal = (int) (baseValue * slider.getValue() / 100.0);
                valueText.setText(String.valueOf(calculatedVal));
            }
        } catch (Exception e) {
            Log.e("UpdateBaseIntValue", "Klaida atnaujinant bazinę sveikų reikšmę", e);
        }
    }

    private void updateSensorColumn(TextView[] views, String[] sensorValues) {
        int limit = Math.min(views.length, Math.min(sensorValues.length, robotSensorCount));
        for (int i = 0; i < views.length; i++) {
            if (views[i] == null) continue;
            if (i < robotSensorCount) {
                views[i].setVisibility(View.VISIBLE);
            } else {
                views[i].setVisibility(View.GONE);
            }
            if (i < limit) {
                views[i].setText(formatVerticalTopDown(sensorValues[i]));
            } else if (i < robotSensorCount) {
                views[i].setText("");
            }
        }
    }

    private void applySensorCountUI() {
        float textSp;
        if (robotSensorCount >= 16) {
            textSp = 10f;
        } else if (robotSensorCount >= 14) {
            textSp = 11f;
        } else {
            textSp = 12f;
        }
        for (int i = 0; i < liveValueViews.length; i++) {
            int vis = (i < robotSensorCount) ? View.VISIBLE : View.GONE;
            if (liveValueViews[i] != null) {
                liveValueViews[i].setVisibility(vis);
                liveValueViews[i].setTextSize(TypedValue.COMPLEX_UNIT_SP, textSp);
            }
            if (minValueViews[i] != null) {
                minValueViews[i].setVisibility(vis);
                minValueViews[i].setTextSize(TypedValue.COMPLEX_UNIT_SP, textSp);
            }
            if (maxValueViews[i] != null) {
                maxValueViews[i].setVisibility(vis);
                maxValueViews[i].setTextSize(TypedValue.COMPLEX_UNIT_SP, textSp);
            }
        }
    }

    private void updateTestButtons() {
        if (motorTestBtn != null) {
            motorTestBtn.setText(motorTestRunning ? R.string.btn_motor_test_stop : R.string.btn_motor_test);
        }
        if (edfTestBtn != null) {
            edfTestBtn.setText(edfTestRunning ? R.string.btn_edf_test_stop : R.string.btn_edf_test);
        }
    }

    private void setupProfileUi() {
        if (profileToggleGroup == null) return;
        profileToggleGroup.check(R.id.profile_adv_btn);
        selectedProfile = "ADV";
        applyProfileUi();
        profileToggleGroup.addOnButtonCheckedListener((group, checkedId, isChecked) -> {
            if (!isChecked) return;
            if (suppressUiActions) return;
            if (checkedId == R.id.profile_adv_btn) selectedProfile = "ADV";
            else if (checkedId == R.id.profile_basic_btn) selectedProfile = "BASIC";
            applyProfileUi();
            sendCommand("MODE:" + selectedProfile);
        });
    }

    private void applyProfileUi() {
        boolean adv = "ADV".equals(selectedProfile);
        boolean basic = "BASIC".equals(selectedProfile);

        setViewVisible(R.id.kpBlock, true);
        setViewVisible(R.id.kdBlock, true);
        setViewVisible(R.id.gBlock, true);
        setViewVisible(R.id.gpBlock, true);
        setViewVisible(R.id.edfBlock, true);

        setViewVisible(R.id.rpBlock, !basic);
        setViewVisible(R.id.sloBlock, !basic);
        setViewVisible(R.id.korBlock, !basic);

        setViewVisible(R.id.threshold_row, true);
        setViewVisible(R.id.out_mode_switch, adv);
        setViewVisible(R.id.out_time_row, adv);
        setViewVisible(R.id.out_react_section, adv);
        updateDragStartDelayUi();

        // Keep EDF capability logic on top of profile filtering.
        applyRobotCapabilities();
    }

    private void updateDragStartDelayUi() {
        boolean show = dragSwitch != null && dragSwitch.isChecked();
        setViewVisible(R.id.drag_start_delay_row, show);
    }

    private void openPresetManager() {
        ArrayList<Preset> presets = loadPresets();
        if (presets.isEmpty()) {
            Toast.makeText(this, "No presets saved", Toast.LENGTH_SHORT).show();
            return;
        }
        sortPresets(presets);
        String[] labels = new String[presets.size()];
        for (int i = 0; i < presets.size(); i++) {
            Preset preset = presets.get(i);
            String robot = preset.robotId == null || preset.robotId.trim().isEmpty() ? "-" : preset.robotId.trim();
            labels[i] = preset.name + "\n" + formatTimestamp(preset.updatedAt) + "  |  " + robot;
        }
        new AlertDialog.Builder(this)
                .setTitle("Presets")
                .setItems(labels, (dialog, which) -> showPresetActions(presets.get(which)))
                .setNegativeButton("Close", null)
                .show();
    }

    private void showPresetActions(Preset preset) {
        String[] actions = new String[]{"Load to form", "Send to robot", "Rename", "Delete"};
        new AlertDialog.Builder(this)
                .setTitle(preset.name)
                .setItems(actions, (dialog, which) -> {
                    switch (which) {
                        case 0:
                            applyPresetToForm(preset);
                            break;
                        case 1:
                            applyPresetToForm(preset);
                            sendAllParameters();
                            Toast.makeText(this, "Preset sent to robot", Toast.LENGTH_SHORT).show();
                            break;
                        case 2:
                            promptRenamePreset(preset);
                            break;
                        case 3:
                            confirmDeletePreset(preset);
                            break;
                    }
                })
                .setNegativeButton("Cancel", null)
                .show();
    }

    private void promptSavePresetAsNew() {
        promptForPresetName("Save preset", "", name -> {
            Preset preset = captureCurrentPreset();
            preset.id = generatePresetId();
            preset.name = name;
            long now = System.currentTimeMillis();
            preset.createdAt = now;
            preset.updatedAt = now;
            ArrayList<Preset> presets = loadPresets();
            presets.add(preset);
            savePresets(presets);
            currentPresetId = preset.id;
            refreshCurrentPresetUi();
            Toast.makeText(this, "Preset saved", Toast.LENGTH_SHORT).show();
        });
    }

    private void updateSelectedPreset() {
        if (currentPresetId == null || currentPresetId.trim().isEmpty()) {
            Toast.makeText(this, "Load or save a preset first", Toast.LENGTH_SHORT).show();
            return;
        }
        ArrayList<Preset> presets = loadPresets();
        for (int i = 0; i < presets.size(); i++) {
            Preset preset = presets.get(i);
            if (currentPresetId.equals(preset.id)) {
                Preset updated = captureCurrentPreset();
                updated.id = preset.id;
                updated.name = preset.name;
                updated.createdAt = preset.createdAt;
                updated.updatedAt = System.currentTimeMillis();
                presets.set(i, updated);
                savePresets(presets);
                refreshCurrentPresetUi();
                Toast.makeText(this, "Preset updated", Toast.LENGTH_SHORT).show();
                return;
            }
        }
        currentPresetId = null;
        refreshCurrentPresetUi();
        Toast.makeText(this, "Selected preset no longer exists", Toast.LENGTH_SHORT).show();
    }

    private void promptRenamePreset(Preset preset) {
        promptForPresetName("Rename preset", preset.name, name -> {
            ArrayList<Preset> presets = loadPresets();
            for (Preset item : presets) {
                if (preset.id.equals(item.id)) {
                    item.name = name;
                    item.updatedAt = System.currentTimeMillis();
                    savePresets(presets);
                    if (preset.id.equals(currentPresetId)) {
                        refreshCurrentPresetUi();
                    }
                    Toast.makeText(this, "Preset renamed", Toast.LENGTH_SHORT).show();
                    return;
                }
            }
        });
    }

    private void confirmDeletePreset(Preset preset) {
        new AlertDialog.Builder(this)
                .setTitle("Delete preset?")
                .setMessage(preset.name)
                .setPositiveButton("Delete", (dialog, which) -> {
                    ArrayList<Preset> presets = loadPresets();
                    presets.removeIf(item -> preset.id.equals(item.id));
                    savePresets(presets);
                    if (preset.id.equals(currentPresetId)) {
                        currentPresetId = null;
                        refreshCurrentPresetUi();
                    }
                    Toast.makeText(this, "Preset deleted", Toast.LENGTH_SHORT).show();
                })
                .setNegativeButton("Cancel", null)
                .show();
    }

    private void promptForPresetName(String title, String initialValue, NameCallback callback) {
        final EditText input = new EditText(this);
        input.setInputType(InputType.TYPE_CLASS_TEXT);
        input.setText(initialValue);
        input.setSelection(input.getText().length());
        new AlertDialog.Builder(this)
                .setTitle(title)
                .setView(input)
                .setPositiveButton("Save", (dialog, which) -> {
                    String name = input.getText() == null ? "" : input.getText().toString().trim();
                    if (name.isEmpty()) {
                        Toast.makeText(this, "Preset name required", Toast.LENGTH_SHORT).show();
                        return;
                    }
                    callback.onName(name);
                })
                .setNegativeButton("Cancel", null)
                .show();
    }

    private Preset captureCurrentPreset() {
        Preset preset = new Preset();
        preset.robotId = robotId == null ? "" : robotId.trim();
        preset.mode = selectedProfile == null ? "ADV" : selectedProfile;
        preset.kpBase = readBaseValue(R.id.kpBlock, "0.1");
        preset.kdBase = readBaseValue(R.id.kdBlock, "0.1");
        preset.gBase = readBaseValue(R.id.gBlock, "0");
        preset.gpBase = readBaseValue(R.id.gpBlock, "0");
        preset.edfBase = readBaseValue(R.id.edfBlock, "0");
        preset.rpBase = readBaseValue(R.id.rpBlock, "0");
        preset.sloBase = readBaseValue(R.id.sloBlock, "0");
        preset.korBase = readBaseValue(R.id.korBlock, "0");
        preset.kpSlider = readSliderValue(R.id.kpBlock);
        preset.kdSlider = readSliderValue(R.id.kdBlock);
        preset.gSlider = readSliderValue(R.id.gBlock);
        preset.gpSlider = readSliderValue(R.id.gpBlock);
        preset.edfSlider = readSliderValue(R.id.edfBlock);
        preset.rpSlider = readSliderValue(R.id.rpBlock);
        preset.sloSlider = readSliderValue(R.id.sloBlock);
        preset.korSlider = readSliderValue(R.id.korBlock);
        preset.thresholdPct = parseIntInput(thresholdPctInput, 75);
        preset.outMode = outModeSwitch != null && outModeSwitch.isChecked();
        preset.outTime = parseIntInput(outTimeInput, 300);
        preset.dragEnabled = dragSwitch != null && dragSwitch.isChecked();
        preset.dragStartDelay = parseIntInput(dragStartDelayInput, 5000);
        preset.steerInvert = steerInvertSwitch != null && steerInvertSwitch.isChecked();
        preset.outReact = getOutReactMode();
        preset.outActMs = parseIntInput(outActMsInput, 70);
        preset.outRevSpeed = parseIntInput(outRevSpeedInput, 90);
        preset.straightMs = parseIntInput(straightMsInput, 250);
        preset.straightErr = parseIntInput(straightErrInput, 800);
        preset.driveType = robotDriveType == null ? "BRUSHED" : robotDriveType;
        return preset;
    }

    private void applyPresetToForm(Preset preset) {
        suppressUiActions = true;
        try {
            currentPresetId = preset.id;
            selectedProfile = "BASIC".equalsIgnoreCase(preset.mode) ? "BASIC" : "ADV";
            if (profileToggleGroup != null) {
                profileToggleGroup.check("BASIC".equals(selectedProfile) ? R.id.profile_basic_btn : R.id.profile_adv_btn);
            }
            applyProfileUi();
            setBlockValues(R.id.kpBlock, preset.kpBase, preset.kpSlider);
            setBlockValues(R.id.kdBlock, preset.kdBase, preset.kdSlider);
            setBlockValues(R.id.gBlock, preset.gBase, preset.gSlider);
            setBlockValues(R.id.gpBlock, preset.gpBase, preset.gpSlider);
            setBlockValues(R.id.edfBlock, preset.edfBase, preset.edfSlider);
            setBlockValues(R.id.rpBlock, preset.rpBase, preset.rpSlider);
            setBlockValues(R.id.sloBlock, preset.sloBase, preset.sloSlider);
            setBlockValues(R.id.korBlock, preset.korBase, preset.korSlider);
            if (thresholdPctInput != null) thresholdPctInput.setText(String.valueOf(preset.thresholdPct));
            if (outModeSwitch != null) outModeSwitch.setChecked(preset.outMode);
            if (outTimeInput != null) outTimeInput.setText(String.valueOf(preset.outTime));
            if (dragSwitch != null) dragSwitch.setChecked(preset.dragEnabled);
            if (dragStartDelayInput != null) dragStartDelayInput.setText(String.valueOf(preset.dragStartDelay));
            if (steerInvertSwitch != null) steerInvertSwitch.setChecked(preset.steerInvert);
            setOutReactMode(preset.outReact);
            if (outActMsInput != null) outActMsInput.setText(String.valueOf(preset.outActMs));
            if (outRevSpeedInput != null) outRevSpeedInput.setText(String.valueOf(preset.outRevSpeed));
            if (straightMsInput != null) straightMsInput.setText(String.valueOf(preset.straightMs));
            if (straightErrInput != null) straightErrInput.setText(String.valueOf(preset.straightErr));
            robotDriveType = preset.driveType == null ? robotDriveType : preset.driveType;
            updateDragStartDelayUi();
            applyRobotCapabilities();
            refreshCurrentPresetUi();
            Toast.makeText(this, "Preset loaded to form", Toast.LENGTH_SHORT).show();
        } finally {
            suppressUiActions = false;
        }
    }

    private void setBlockValues(int blockId, String baseValue, int sliderPercent) {
        View block = findViewById(blockId);
        if (block == null) return;
        TextInputEditText base = block.findViewById(R.id.base);
        Slider slider = block.findViewById(R.id.slider);
        if (base != null) {
            base.setText(baseValue == null ? "" : baseValue);
        }
        if (slider != null) {
            slider.setValue(Math.max(0, Math.min(100, sliderPercent)));
        }
    }

    private String readBaseValue(int blockId, String fallback) {
        View block = findViewById(blockId);
        if (block == null) return fallback;
        TextInputEditText base = block.findViewById(R.id.base);
        if (base == null || base.getText() == null) return fallback;
        String value = base.getText().toString().trim();
        return value.isEmpty() ? fallback : value;
    }

    private int readSliderValue(int blockId) {
        View block = findViewById(blockId);
        if (block == null) return 100;
        Slider slider = block.findViewById(R.id.slider);
        return slider == null ? 100 : Math.round(slider.getValue());
    }

    private int parseIntInput(TextInputEditText input, int fallback) {
        if (input == null || input.getText() == null) return fallback;
        String text = input.getText().toString().trim();
        if (text.isEmpty()) return fallback;
        try {
            return Integer.parseInt(text);
        } catch (NumberFormatException e) {
            return fallback;
        }
    }

    private ArrayList<Preset> loadPresets() {
        SharedPreferences prefs = getSharedPreferences(PRESETS_PREFS, MODE_PRIVATE);
        String json = prefs.getString(PRESETS_KEY, "[]");
        ArrayList<Preset> presets = new ArrayList<>();
        try {
            JSONArray array = new JSONArray(json);
            for (int i = 0; i < array.length(); i++) {
                JSONObject obj = array.optJSONObject(i);
                if (obj != null) {
                    presets.add(Preset.fromJson(obj));
                }
            }
        } catch (JSONException e) {
            Log.e("Presets", "Failed to parse presets", e);
        }
        return presets;
    }

    private void savePresets(ArrayList<Preset> presets) {
        JSONArray array = new JSONArray();
        for (Preset preset : presets) {
            array.put(preset.toJson());
        }
        getSharedPreferences(PRESETS_PREFS, MODE_PRIVATE)
                .edit()
                .putString(PRESETS_KEY, array.toString())
                .apply();
    }

    private void sortPresets(ArrayList<Preset> presets) {
        Collections.sort(presets, Comparator.comparingLong((Preset p) -> p.updatedAt).reversed());
    }

    private Preset findPresetById(String presetId) {
        if (presetId == null) return null;
        ArrayList<Preset> presets = loadPresets();
        for (Preset preset : presets) {
            if (presetId.equals(preset.id)) return preset;
        }
        return null;
    }

    private void refreshCurrentPresetUi() {
        Preset preset = findPresetById(currentPresetId);
        if (preset == null) {
            currentPresetId = null;
            if (currentPresetLabel != null) currentPresetLabel.setText(R.string.current_preset_none);
            if (currentPresetMeta != null) currentPresetMeta.setText("");
            if (presetUpdateBtn != null) presetUpdateBtn.setEnabled(false);
            return;
        }
        if (currentPresetLabel != null) {
            currentPresetLabel.setText(getString(R.string.current_preset_format, preset.name));
        }
        if (currentPresetMeta != null) {
            String robot = preset.robotId == null || preset.robotId.trim().isEmpty() ? "-" : preset.robotId.trim();
            currentPresetMeta.setText(
                    getString(R.string.preset_updated_format, formatTimestamp(preset.updatedAt)) +
                            "  |  " +
                            getString(R.string.preset_robot_format, robot)
            );
        }
        if (presetUpdateBtn != null) presetUpdateBtn.setEnabled(true);
    }

    private String formatTimestamp(long millis) {
        if (millis <= 0) return "-";
        SimpleDateFormat format = new SimpleDateFormat("yyyy-MM-dd HH:mm", Locale.getDefault());
        return format.format(new Date(millis));
    }

    private String generatePresetId() {
        return "preset_" + System.currentTimeMillis();
    }

    private interface NameCallback {
        void onName(String name);
    }

    private static class Preset {
        String id;
        String name;
        String robotId;
        String driveType;
        String mode;
        String kpBase;
        String kdBase;
        String gBase;
        String gpBase;
        String edfBase;
        String rpBase;
        String sloBase;
        String korBase;
        int kpSlider;
        int kdSlider;
        int gSlider;
        int gpSlider;
        int edfSlider;
        int rpSlider;
        int sloSlider;
        int korSlider;
        int thresholdPct;
        boolean outMode;
        int outTime;
        boolean dragEnabled;
        int dragStartDelay;
        boolean steerInvert;
        int outReact;
        int outActMs;
        int outRevSpeed;
        int straightMs;
        int straightErr;
        long createdAt;
        long updatedAt;

        JSONObject toJson() {
            JSONObject obj = new JSONObject();
            try {
                obj.put("id", id);
                obj.put("name", name);
                obj.put("robotId", robotId);
                obj.put("driveType", driveType);
                obj.put("mode", mode);
                obj.put("kpBase", kpBase);
                obj.put("kdBase", kdBase);
                obj.put("gBase", gBase);
                obj.put("gpBase", gpBase);
                obj.put("edfBase", edfBase);
                obj.put("rpBase", rpBase);
                obj.put("sloBase", sloBase);
                obj.put("korBase", korBase);
                obj.put("kpSlider", kpSlider);
                obj.put("kdSlider", kdSlider);
                obj.put("gSlider", gSlider);
                obj.put("gpSlider", gpSlider);
                obj.put("edfSlider", edfSlider);
                obj.put("rpSlider", rpSlider);
                obj.put("sloSlider", sloSlider);
                obj.put("korSlider", korSlider);
                obj.put("thresholdPct", thresholdPct);
                obj.put("outMode", outMode);
                obj.put("outTime", outTime);
                obj.put("dragEnabled", dragEnabled);
                obj.put("dragStartDelay", dragStartDelay);
                obj.put("steerInvert", steerInvert);
                obj.put("outReact", outReact);
                obj.put("outActMs", outActMs);
                obj.put("outRevSpeed", outRevSpeed);
                obj.put("straightMs", straightMs);
                obj.put("straightErr", straightErr);
                obj.put("createdAt", createdAt);
                obj.put("updatedAt", updatedAt);
            } catch (JSONException ignored) {
            }
            return obj;
        }

        static Preset fromJson(JSONObject obj) {
            Preset preset = new Preset();
            preset.id = obj.optString("id", "");
            preset.name = obj.optString("name", "Preset");
            preset.robotId = obj.optString("robotId", "");
            preset.driveType = obj.optString("driveType", "BRUSHED");
            preset.mode = obj.optString("mode", "ADV");
            preset.kpBase = obj.optString("kpBase", "0.1");
            preset.kdBase = obj.optString("kdBase", "0.1");
            preset.gBase = obj.optString("gBase", "0");
            preset.gpBase = obj.optString("gpBase", "0");
            preset.edfBase = obj.optString("edfBase", "0");
            preset.rpBase = obj.optString("rpBase", "0");
            preset.sloBase = obj.optString("sloBase", "0");
            preset.korBase = obj.optString("korBase", "0");
            preset.kpSlider = obj.optInt("kpSlider", 100);
            preset.kdSlider = obj.optInt("kdSlider", 100);
            preset.gSlider = obj.optInt("gSlider", 100);
            preset.gpSlider = obj.optInt("gpSlider", 100);
            preset.edfSlider = obj.optInt("edfSlider", 0);
            preset.rpSlider = obj.optInt("rpSlider", 100);
            preset.sloSlider = obj.optInt("sloSlider", 100);
            preset.korSlider = obj.optInt("korSlider", 100);
            preset.thresholdPct = obj.optInt("thresholdPct", 75);
            preset.outMode = obj.optBoolean("outMode", false);
            preset.outTime = obj.optInt("outTime", 300);
            preset.dragEnabled = obj.optBoolean("dragEnabled", false);
            preset.dragStartDelay = obj.optInt("dragStartDelay", 5000);
            preset.steerInvert = obj.optBoolean("steerInvert", false);
            preset.outReact = obj.optInt("outReact", 0);
            preset.outActMs = obj.optInt("outActMs", 70);
            preset.outRevSpeed = obj.optInt("outRevSpeed", 90);
            preset.straightMs = obj.optInt("straightMs", 250);
            preset.straightErr = obj.optInt("straightErr", 800);
            preset.createdAt = obj.optLong("createdAt", 0L);
            preset.updatedAt = obj.optLong("updatedAt", 0L);
            return preset;
        }
    }

    private int getOutReactMode() {
        if (outReactGroup == null) return 0;
        int id = outReactGroup.getCheckedButtonId();
        if (id == R.id.out_react_stop) return 1;
        if (id == R.id.out_react_reverse) return 2;
        return 0;
    }

    private void setOutReactMode(int mode) {
        if (outReactGroup == null) return;
        if (mode == 1) outReactGroup.check(R.id.out_react_stop);
        else if (mode == 2) outReactGroup.check(R.id.out_react_reverse);
        else outReactGroup.check(R.id.out_react_off);
    }

    private void sendClampedInt(TextInputEditText input, String key, int min, int max) {
        if (input == null) return;
        String t = input.getText() == null ? "" : input.getText().toString().trim();
        if (t.isEmpty()) return;
        int v = Math.max(min, Math.min(max, Integer.parseInt(t)));
        sendCommand(key + ":" + v);
    }

    private void setClampedInt(TextInputEditText input, String valueStr, int min, int max) {
        if (input == null) return;
        int v = Math.max(min, Math.min(max, Integer.parseInt(valueStr.trim())));
        input.setText(String.valueOf(v));
    }

    private void setViewVisible(int id, boolean visible) {
        View v = findViewById(id);
        if (v != null) v.setVisibility(visible ? View.VISIBLE : View.GONE);
    }

    private void applyRobotCapabilities() {
        View edfBlock = findViewById(R.id.edfBlock);
        if (edfBlock != null) {
            setEnabledRecursive(edfBlock, robotHasEdf);
            edfBlock.setAlpha(robotHasEdf ? 1.0f : 0.45f);
            if (!robotHasEdf) {
                TextInputEditText base = edfBlock.findViewById(R.id.base);
                Slider slider = edfBlock.findViewById(R.id.slider);
                TextView value = edfBlock.findViewById(R.id.value);
                if (base != null) base.setText("0");
                if (slider != null) slider.setValue(0f);
                if (value != null) value.setText("0");
            }
        }

        if (edfTestBtn != null) {
            if (!robotHasEdf && edfTestRunning) {
                sendCommand("EDFTEST_OFF");
                edfTestRunning = false;
            }
            edfTestBtn.setEnabled(robotHasEdf);
            edfTestBtn.setAlpha(robotHasEdf ? 1.0f : 0.45f);
            updateTestButtons();
        }
    }

    private void setEnabledRecursive(View view, boolean enabled) {
        view.setEnabled(enabled);
        if (view instanceof ViewGroup) {
            ViewGroup group = (ViewGroup) view;
            for (int i = 0; i < group.getChildCount(); i++) {
                setEnabledRecursive(group.getChildAt(i), enabled);
            }
        }
    }

    private void updateRobotNameLabel() {
        if (robotNameView == null) return;
        String name = (robotId == null) ? "" : robotId.trim();
        if (name.isEmpty()) {
            robotNameView.setText(getString(R.string.robot_name_unknown));
        } else {
            robotNameView.setText(getString(R.string.robot_name_format, name));
        }
    }

    private String formatVerticalTopDown(String value) {
        String v = value == null ? "" : value.trim();
        if (v.isEmpty()) return "";
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < v.length(); i++) {
            sb.append(v.charAt(i));
            if (i < v.length() - 1) sb.append('\n');
        }
        return sb.toString();
    }

    private void handleCalibrationMessage(String msg) {
        if (calibrationStatus == null || calibrationProgress == null || calibrationStatusContainer == null) return;

        if (msg.equals("CAL:START")) {
            calibrationStatusContainer.setVisibility(View.VISIBLE);
            calibrationProgress.setProgress(0);
            calibrationStatus.setText("Calibration: 0%");
            return;
        }

        if (msg.startsWith("CAL:PROG:")) {
            try {
                String raw = msg.substring(9).trim();
                String digits = raw.replaceAll("[^0-9]", "");
                if (digits.isEmpty()) return;
                int pct = Integer.parseInt(digits);
                pct = Math.max(0, Math.min(100, pct));
                calibrationStatusContainer.setVisibility(View.VISIBLE);
                calibrationProgress.setProgress(pct);
                calibrationStatus.setText("Calibration: " + pct + "%");
            } catch (NumberFormatException e) {
                Log.e("Calibration", "Bad progress: " + msg, e);
            }
            return;
        }

        if (msg.equals("CAL:DONE")) {
            calibrationProgress.setProgress(100);
            calibrationStatus.setText("Calibration: done");
        }
    }

    @Override
    protected void onDestroy() {
        super.onDestroy();
        listenRunning = false;
        try {
            if (bluetoothSocket != null) bluetoothSocket.close();
        } catch (IOException e) {
            Log.e("BluetoothError", "Bluetooth socket close error", e);
        }
    }
}
