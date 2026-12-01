using System;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.IO.Ports;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;
using Thorlabs.MotionControl.DeviceManagerCLI;
using Thorlabs.MotionControl.GenericMotorCLI.ControlParameters;
using Thorlabs.MotionControl.GenericMotorCLI.Settings;
using Thorlabs.MotionControl.KCube.DCServoCLI;
using static System.Windows.Forms.AxHost;

namespace Motorized_stage_GUI_TTL
{
    public partial class Form1 : Form
    {

        KCubeDCServo xStage;
        KCubeDCServo yStage;
        Thread motionThread;
        SerialPort arduinoPort;
        bool stopRequested = false;

        private bool isTriggeringEnabled = false;
        private bool isLoopingEnabled = false;
        private bool stopRequestedcustom = false;
        public Form1()
        {
            InitializeComponent();
        }


        private void startButton_Click(object sender, EventArgs e)
        {
            string motionType = motionTypeComboBox.SelectedItem.ToString();
            decimal stepSize = (decimal)stepsizeInput.Value;
            decimal startX = (decimal)startXPositionInput.Value;
            decimal starty = (decimal)startYPositionInput.Value;
            int cycles = (int)cyclecountinput.Value;
            decimal pause = (decimal)pausetimeinput.Value;
            decimal velocity = (decimal)Velocityinput.Value;
            decimal acceleration = (decimal)AccelerationInput.Value;
            decimal cyclePauseSeconds = (decimal)this.cyclePauseInput.Value;
            int positionsPerCycle = (int)positionsPerCycleInput.Value;
            string comPort = comPortTextBox.Text.Trim(); 
            string SerialX = ISerialX.Text.Trim();
            string SerialY = ISerialY.Text.Trim();
            int numline = (int)numLinesInput.Value;
            decimal LineGap = (decimal)LinesGapInput.Value;


            stopRequested = false;

            
                motionThread = new Thread(() =>
                {
                    if (motionType == "Single-axis") RunSingleAxisMotion(stepSize,startX,starty, cycles, pause, cyclePauseSeconds, velocity, acceleration, positionsPerCycle, comPort, SerialX, SerialY);
            else if (motionType == "Diagonal") RunDiagonalMotion(stepSize,startX,starty,cycles,pause, cyclePauseSeconds, velocity, acceleration, positionsPerCycle, comPort, SerialX, SerialY);
            else if (motionType == "S-pattern") RunSGridMotion(stepSize,startX, starty,cycles, pause, cyclePauseSeconds, velocity, acceleration, positionsPerCycle, comPort, SerialX, SerialY, numline, LineGap);
            else if (motionType == "Single-axis (No Trigger)") RunSingleAxisMotion_NoTrigger(stepSize,startX, starty, cycles, pause, cyclePauseSeconds, velocity, acceleration, positionsPerCycle, SerialX, SerialY);
            else if (motionType == "Diagonal (No Trigger)") RunDiagonalMotion_NoTrigger(stepSize,startX, starty,cycles, pause, cyclePauseSeconds, velocity, acceleration, positionsPerCycle, SerialX, SerialY);
            else if (motionType == "S-pattern (No Trigger)") RunSGridMotion_NoTrigger(stepSize,startX, starty,cycles, pause, cyclePauseSeconds, velocity, acceleration, positionsPerCycle, SerialX, SerialY, numline, LineGap);

                    if (arduinoPort != null && arduinoPort.IsOpen)
                        arduinoPort.Close();
        });
            motionThread.IsBackground = true;
            motionThread.Start();
                
            }
            

        private void label1_Click(object sender, EventArgs e)
        {

        }

        private void RunDiagonalMotion(decimal stepSize,decimal startX,decimal starty, int cycles, decimal pause, decimal cyclePauseSeconds, decimal velocity, decimal acceleration, int positionsPerCycle, string comPort, string SerialX, string SerialY)
        {
            try
            {
                Invoke(new Action(() => logTextBox.AppendText("Connecting X and Y stages...\r\n")));
                DeviceManagerCLI.BuildDeviceList();

                xStage = KCubeDCServo.CreateKCubeDCServo(SerialX);  
                yStage = KCubeDCServo.CreateKCubeDCServo(SerialY);

                xStage.Connect(SerialX);
                yStage.Connect(SerialY);

                xStage.LoadMotorConfiguration(SerialX);
                yStage.LoadMotorConfiguration(SerialY);

                xStage.WaitForSettingsInitialized(5000);
                yStage.WaitForSettingsInitialized(5000);

                xStage.StartPolling(250); Thread.Sleep(500); xStage.EnableDevice(); Thread.Sleep(500);
                yStage.StartPolling(250); Thread.Sleep(500); yStage.EnableDevice(); Thread.Sleep(500);


                var velParams = new VelocityParameters { MaxVelocity = velocity, Acceleration = acceleration, MinVelocity = 0 };
                xStage.SetVelocityParams(velParams);
                yStage.SetVelocityParams(velParams);

                xStage.Home(60000);
                yStage.Home(60000);
                while (xStage.Status.IsInMotion || yStage.Status.IsInMotion) Thread.Sleep(100);

                bool closePortWhenDone = false;
                if (!string.IsNullOrWhiteSpace(comPort))
                {
                    try
                    {
                        if (arduinoPort == null || !arduinoPort.IsOpen || arduinoPort.PortName != comPort)
                        {
                            try { if (arduinoPort?.IsOpen == true) arduinoPort.Close(); } catch { }

                            arduinoPort = new SerialPort(comPort, 9600)
                            {
                                // If your board resets on open, set both false to avoid reset:
                                DtrEnable = false,   // CHANGED: avoid auto-reset (use true if your sketch needs it)
                                RtsEnable = false,   // CHANGED
                                NewLine = "\n",
                                WriteTimeout = 500,
                                ReadTimeout = 500
                            };
                            arduinoPort.Open();

                            // If you keep DTR/RTS true, add a longer settle. With false, short is fine:
                            Thread.Sleep(200);                    // CHANGED: settle a bit
                            arduinoPort.DiscardInBuffer();        // CHANGED
                            arduinoPort.DiscardOutBuffer();       // CHANGED

                            // Warm-up newline so the first real FIRE isn't eaten on some boards
                            try { arduinoPort.WriteLine(""); } catch { }
                            Thread.Sleep(20);

                            closePortWhenDone = true;
                            Invoke(new Action(() => logTextBox.AppendText($"[Serial] Opened {comPort}\r\n")));
                        }
                    }
                    catch (Exception ex)
                    {
                        Invoke(new Action(() => logTextBox.AppendText($"[Serial] Open failed: {ex.Message}\r\n")));
                        // proceed without triggering
                    }
                }
                else
                {
                    Invoke(new Action(() => logTextBox.AppendText("[Serial] No COM port specified; triggering disabled.\r\n")));
                }

                int totalPositions = positionsPerCycle * cycles;
                double estimatedPerPosition = (double)pause + 1.0; // 1 sec move + pause
                double totalEstimatedTime = (estimatedPerPosition * totalPositions) + ((double)cyclePauseSeconds * cycles);

                DateTime eta = DateTime.Now.AddSeconds(totalEstimatedTime);

                Invoke(new Action(() => logTextBox.AppendText($"▶️ Estimated Completion Time: {eta.ToString("HH:mm:ss")}\r\n")));

                xStage.SetMoveAbsolutePosition(startX);
                yStage.SetMoveAbsolutePosition(starty);
                xStage.MoveAbsolute(60000);
                yStage.MoveAbsolute(60000);
                while (xStage.Status.IsInMotion || yStage.Status.IsInMotion) Thread.Sleep(100);

                for (int cycle = 1; cycle <= cycles && !stopRequested; cycle++)
                {
                    Invoke(new Action(() => logTextBox.AppendText($"Cycle {cycle} (Diagonal)...\r\n")));

                    for (int i = 0; i < positionsPerCycle && !stopRequested; i++)
                    {
                        decimal xpos = startX + i * stepSize;
                        decimal ypos = starty + i * stepSize;  

                        xStage.SetMoveAbsolutePosition(xpos);
                        yStage.SetMoveAbsolutePosition(ypos);

                        Thread xThread = new Thread(() => xStage.MoveAbsolute(60000));
                        Thread yThread = new Thread(() => yStage.MoveAbsolute(60000));
                        xThread.Start();
                        yThread.Start();
                        xThread.Join();
                        yThread.Join();

                        if (cycle == 1 && i == 0) Thread.Sleep(50);

                        if (arduinoPort != null && arduinoPort.IsOpen)
                        {
                            try { arduinoPort.WriteLine("FIRE"); }   // change to "fire" or CRLF if your sketch requires
                            catch (Exception ex)
                            {
                                Invoke(new Action(() => logTextBox.AppendText($"[Serial] Write failed: {ex.Message}\r\n")));
                            }
                        }

                        Invoke(new Action(() => logTextBox.AppendText($"Dropped at (X={xpos}, Y={xpos})\r\n")));

                        Thread.Sleep((int)(pause * 1000));
                    }

                    Thread.Sleep((int)(cyclePauseSeconds * 1000)); // Pause between cycles

                   
                    xStage.SetMoveAbsolutePosition(startX);
                    yStage.SetMoveAbsolutePosition(starty);
                    xStage.MoveAbsolute(60000);
                    yStage.MoveAbsolute(60000);
                    while (xStage.Status.IsInMotion || yStage.Status.IsInMotion) Thread.Sleep(100);

                }

                // Return home at end
                xStage.SetMoveAbsolutePosition(0.0m);
                yStage.SetMoveAbsolutePosition(0.0m);
                xStage.MoveAbsolute(60000);
                yStage.MoveAbsolute(60000);
                while (xStage.Status.IsInMotion || yStage.Status.IsInMotion) Thread.Sleep(100);

                if (closePortWhenDone && arduinoPort != null)
                {
                    try { arduinoPort.Close(); Invoke(new Action(() => logTextBox.AppendText("[Serial] Closed.\r\n"))); } catch { }
                }

                xStage.StopPolling();
                yStage.StopPolling();
                xStage.Disconnect(true);
                yStage.Disconnect(true);

                Invoke(new Action(() => logTextBox.AppendText("Diagonal motion complete.\r\n")));
            }
            catch (Exception ex)
            {
                Invoke(new Action(() => logTextBox.AppendText($"Error: {ex.Message}\r\n")));
            }
            if (xStage != null) { xStage.StopPolling(); xStage.Disconnect(true); }
            if (yStage != null) { yStage.StopPolling(); yStage.Disconnect(true); }

        }
        private void RunDiagonalMotion_NoTrigger(decimal stepSize, decimal startX, decimal starty, int cycles, decimal pause, decimal cyclePauseSeconds, decimal velocity, decimal acceleration, int positionsPerCycle, string SerialX, string SerialY)
        {
            try
            {
                Invoke(new Action(() => logTextBox.AppendText("Connecting X and Y stages...\r\n")));
                DeviceManagerCLI.BuildDeviceList();

                xStage = KCubeDCServo.CreateKCubeDCServo(SerialX);
                yStage = KCubeDCServo.CreateKCubeDCServo(SerialY);

                xStage.Connect(SerialX);
                yStage.Connect(SerialY);

                xStage.LoadMotorConfiguration(SerialX);
                yStage.LoadMotorConfiguration(SerialY);

                xStage.WaitForSettingsInitialized(5000);
                yStage.WaitForSettingsInitialized(5000);

                xStage.StartPolling(250); Thread.Sleep(500); xStage.EnableDevice(); Thread.Sleep(500);
                yStage.StartPolling(250); Thread.Sleep(500); yStage.EnableDevice(); Thread.Sleep(500);

                var velParams = new VelocityParameters { MaxVelocity = velocity, Acceleration = acceleration, MinVelocity = 0 };
                xStage.SetVelocityParams(velParams);
                yStage.SetVelocityParams(velParams);

                xStage.Home(60000);
                yStage.Home(60000);
                Thread.Sleep(1000);

                xStage.SetMoveAbsolutePosition(startX);
                yStage.SetMoveAbsolutePosition(starty);
                xStage.MoveAbsolute(60000);
                yStage.MoveAbsolute(60000);
                while (xStage.Status.IsInMotion || yStage.Status.IsInMotion) Thread.Sleep(100);


                for (int cycle = 1; cycle <= cycles && !stopRequested; cycle++)
                {
                    Invoke(new Action(() => logTextBox.AppendText($"Cycle {cycle} (Diagonal)...\r\n")));

                    for (int i = 0; i < positionsPerCycle && !stopRequested; i++)
                    {
                        decimal xpos = startX + i * stepSize;
                        decimal ypos = starty + i * stepSize;

                        xStage.SetMoveAbsolutePosition(xpos);
                        yStage.SetMoveAbsolutePosition(ypos);

                        Thread xThread = new Thread(() => xStage.MoveAbsolute(60000));
                        Thread yThread = new Thread(() => yStage.MoveAbsolute(60000));
                        xThread.Start();
                        yThread.Start();
                        xThread.Join();
                        yThread.Join();
                        Invoke(new Action(() => logTextBox.AppendText($"Moved to (X={xpos}, Y={ypos})\r\n")));

                        Thread.Sleep((int)(pause * 1000));
                    }

                    Thread.Sleep((int)(cyclePauseSeconds * 1000)); // Pause between cycles

                    // Return home at end of cycle
                    xStage.SetMoveAbsolutePosition(startX);
                    yStage.SetMoveAbsolutePosition(starty);
                    xStage.MoveAbsolute(60000);
                    yStage.MoveAbsolute(60000);
                    while (xStage.Status.IsInMotion || yStage.Status.IsInMotion) Thread.Sleep(100);

                }

                // Return home at end
                xStage.SetMoveAbsolutePosition(0.0m);
                yStage.SetMoveAbsolutePosition(0.0m);
                xStage.MoveAbsolute(60000);
                yStage.MoveAbsolute(60000);
                while (xStage.Status.IsInMotion || yStage.Status.IsInMotion) Thread.Sleep(100);

                xStage.StopPolling();
                yStage.StopPolling();
                xStage.Disconnect(true);
                yStage.Disconnect(true);

                Invoke(new Action(() => logTextBox.AppendText("Diagonal motion complete.\r\n")));
            }
            catch (Exception ex)
            {
                Invoke(new Action(() => logTextBox.AppendText($"Error: {ex.Message}\r\n")));
            }
            if (xStage != null) { xStage.StopPolling(); xStage.Disconnect(true); }
            if (yStage != null) { yStage.StopPolling(); yStage.Disconnect(true); }

        }

        private void RunSGridMotion(decimal stepSize, decimal startX, decimal starty, int cycles, decimal pause, decimal cyclePauseSeconds, decimal velocity, decimal acceleration, int positionsPerCycle, string comPort, string SerialX, string SerialY, int numline, decimal LineGap)
        {
            try
            {
                Invoke(new Action(() => logTextBox.AppendText("Connecting X and Y stages...\r\n")));
                DeviceManagerCLI.BuildDeviceList();

                xStage = KCubeDCServo.CreateKCubeDCServo(SerialX);  
                yStage = KCubeDCServo.CreateKCubeDCServo(SerialY);  

                xStage.Connect(SerialX);
                yStage.Connect(SerialY);

                xStage.LoadMotorConfiguration(SerialX);
                yStage.LoadMotorConfiguration(SerialY);

                xStage.WaitForSettingsInitialized(5000);
                yStage.WaitForSettingsInitialized(5000);

                xStage.StartPolling(250); Thread.Sleep(500); xStage.EnableDevice(); Thread.Sleep(500);
                yStage.StartPolling(250); Thread.Sleep(500); yStage.EnableDevice(); Thread.Sleep(500);


                var velParams = new VelocityParameters { MaxVelocity = velocity, Acceleration = acceleration, MinVelocity = 0 };
                xStage.SetVelocityParams(velParams);
                yStage.SetVelocityParams(velParams);

                xStage.Home(60000);
                yStage.Home(60000);
                while (xStage.Status.IsInMotion || yStage.Status.IsInMotion) Thread.Sleep(100);

                bool closePortWhenDone = false;
                if (!string.IsNullOrWhiteSpace(comPort))
                {
                    try
                    {
                        if (arduinoPort == null || !arduinoPort.IsOpen || arduinoPort.PortName != comPort)
                        {
                            try { if (arduinoPort?.IsOpen == true) arduinoPort.Close(); } catch { }

                            arduinoPort = new SerialPort(comPort, 9600)
                            {
                                // If your board resets on open, set both false to avoid reset:
                                DtrEnable = false,   // CHANGED: avoid auto-reset (use true if your sketch needs it)
                                RtsEnable = false,   // CHANGED
                                NewLine = "\n",
                                WriteTimeout = 500,
                                ReadTimeout = 500
                            };
                            arduinoPort.Open();

                            // If you keep DTR/RTS true, add a longer settle. With false, short is fine:
                            Thread.Sleep(200);                    // CHANGED: settle a bit
                            arduinoPort.DiscardInBuffer();        // CHANGED
                            arduinoPort.DiscardOutBuffer();       // CHANGED

                            // Warm-up newline so the first real FIRE isn't eaten on some boards
                            try { arduinoPort.WriteLine(""); } catch { }
                            Thread.Sleep(20);

                            closePortWhenDone = true;
                            Invoke(new Action(() => logTextBox.AppendText($"[Serial] Opened {comPort}\r\n")));
                        }
                    }
                    catch (Exception ex)
                    {
                        Invoke(new Action(() => logTextBox.AppendText($"[Serial] Open failed: {ex.Message}\r\n")));
                        // proceed without triggering
                    }
                }
                else
                {
                    Invoke(new Action(() => logTextBox.AppendText("[Serial] No COM port specified; triggering disabled.\r\n")));
                }

                int totalPositions = positionsPerCycle * cycles;
                double estimatedPerPosition = (double)pause + 1.0; // 1 sec move + pause
                double totalEstimatedTime = (estimatedPerPosition * totalPositions) + ((double)cyclePauseSeconds * cycles);

                DateTime eta = DateTime.Now.AddSeconds(totalEstimatedTime);

                Invoke(new Action(() => logTextBox.AppendText($"▶️ Estimated Completion Time: {eta.ToString("HH:mm:ss")}\r\n")));
                xStage.SetMoveAbsolutePosition(startX);
                yStage.SetMoveAbsolutePosition(starty);
                xStage.MoveAbsolute(60000);
                yStage.MoveAbsolute(60000);
                while (xStage.Status.IsInMotion || yStage.Status.IsInMotion) Thread.Sleep(100);


                for (int cycle = 1; cycle <= cycles && !stopRequested; cycle++)
                {
                    Invoke(new Action(() => logTextBox.AppendText($"Cycle {cycle}...\r\n")));

                    for (int row = 0; row < numline && !stopRequested; row++)
                    {
                        decimal yPos = starty + row * LineGap;
                        yStage.SetMoveAbsolutePosition(yPos);
                        yStage.MoveAbsolute(60000);
                        while (yStage.Status.IsInMotion) Thread.Sleep(100);

                        for (int col = 0; col < positionsPerCycle && !stopRequested; col++)
                        {
                            int colIndex = row % 2 == 0 ? col : positionsPerCycle - 1 - col;  // S-pattern direction
                            decimal xPos = startX + colIndex * stepSize;

                            xStage.SetMoveAbsolutePosition(xPos);
                            xStage.MoveAbsolute(60000);
                            while (xStage.Status.IsInMotion) Thread.Sleep(100);

                            if (cycle == 1 && row == 0 && col == 0) Thread.Sleep(50);

                            // Trigger
                            if (arduinoPort != null && arduinoPort.IsOpen)
                            {
                                try
                                {
                                    arduinoPort.WriteLine("FIRE");   // change to "fire" if your sketch expects lowercase
                                }
                                catch (Exception ex)
                                {
                                    Invoke(new Action(() => logTextBox.AppendText($"[Serial] Write failed: {ex.Message}\r\n")));
                                }
                            }

                            Invoke(new Action(() =>
                                logTextBox.AppendText($"Dropped at (X={xPos}, Y={yPos}) mm\r\n")
                            ));
                            Thread.Sleep((int)(pause * 1000));
                        }
                    }

                    Thread.Sleep((int)(cyclePauseSeconds * 1000));  // Pause between cycles

                    
                    xStage.SetMoveAbsolutePosition(startX);
                    xStage.MoveAbsolute(60000);
                    yStage.SetMoveAbsolutePosition(starty);
                    yStage.MoveAbsolute(60000);
                    while (xStage.Status.IsInMotion || yStage.Status.IsInMotion) Thread.Sleep(100);

                    Invoke(new Action(() => logTextBox.AppendText("Returned to home.\r\n")));
                }

                // Return home at end
                xStage.SetMoveAbsolutePosition(0.0m);
                yStage.SetMoveAbsolutePosition(0.0m);
                xStage.MoveAbsolute(60000);
                yStage.MoveAbsolute(60000);
                while (xStage.Status.IsInMotion || yStage.Status.IsInMotion) Thread.Sleep(100);

                if (closePortWhenDone && arduinoPort != null)
                {
                    try { arduinoPort.Close(); Invoke(new Action(() => logTextBox.AppendText("[Serial] Closed.\r\n"))); } catch { }
                }

                xStage.StopPolling();
                yStage.StopPolling();
                xStage.Disconnect(true);
                yStage.Disconnect(true);

                Invoke(new Action(() => logTextBox.AppendText("S-pattern motion complete!\r\n")));
            }
            catch (Exception ex)
            {
                Invoke(new Action(() => logTextBox.AppendText($"Error: {ex.Message}\r\n")));
            }
            if (xStage != null) { xStage.StopPolling(); xStage.Disconnect(true); }
            if (yStage != null) { yStage.StopPolling(); yStage.Disconnect(true); }

        }

        private void RunSGridMotion_NoTrigger(decimal stepSize, decimal startX,decimal starty, int cycles, decimal pause, decimal cyclePauseSeconds, decimal velocity, decimal acceleration, int positionsPerCycle, string SerialX, string SerialY, int numline, decimal LineGap)
        {
            DateTime runStart = DateTime.Now;
            int totalPositions = positionsPerCycle * cycles* numline;
            double estimatedPerPosition = (double)pause + 1.0; // 1 sec move + pause
            double totalEstimatedTime = (estimatedPerPosition * totalPositions) + ((double)cyclePauseSeconds * cycles);
            int positionCounter = 0;

            try
            {
                Invoke(new Action(() => logTextBox.AppendText("Connecting X and Y stages...\r\n")));
                DeviceManagerCLI.BuildDeviceList();

                xStage = KCubeDCServo.CreateKCubeDCServo(SerialX);
                yStage = KCubeDCServo.CreateKCubeDCServo(SerialY);

                xStage.Connect(SerialX);
                yStage.Connect(SerialY);

                xStage.LoadMotorConfiguration(SerialX);
                yStage.LoadMotorConfiguration(SerialY);

                xStage.WaitForSettingsInitialized(5000);
                yStage.WaitForSettingsInitialized(5000);

                xStage.StartPolling(250); Thread.Sleep(500); xStage.EnableDevice(); Thread.Sleep(500);
                yStage.StartPolling(250); Thread.Sleep(500); yStage.EnableDevice(); Thread.Sleep(500);

                var velParams = new VelocityParameters { MaxVelocity = velocity, Acceleration = acceleration, MinVelocity = 0 };
                xStage.SetVelocityParams(velParams);
                yStage.SetVelocityParams(velParams);

                xStage.Home(60000);
                yStage.Home(60000);
                Thread.Sleep(1000);


                xStage.SetMoveAbsolutePosition(startX);
                yStage.SetMoveAbsolutePosition(starty);
                xStage.MoveAbsolute(60000);
                yStage.MoveAbsolute(60000);
                while (xStage.Status.IsInMotion || yStage.Status.IsInMotion) Thread.Sleep(100);

                for (int cycle = 1; cycle <= cycles && !stopRequested; cycle++)
                {
                    Invoke(new Action(() => logTextBox.AppendText($"Cycle {cycle}...\r\n")));

                    for (int row = 0; row < numline && !stopRequested; row++)
                    {
                        decimal yPos = starty + row * LineGap;
                        yStage.SetMoveAbsolutePosition(yPos);
                        yStage.MoveAbsolute(60000);
                        while (yStage.Status.IsInMotion) Thread.Sleep(100);

                        for (int col = 0; col < positionsPerCycle && !stopRequested; col++)
                        {
                            int colIndex = row % 2 == 0 ? col : positionsPerCycle - 1 - col;  // S-pattern direction
                            decimal xPos = startX + colIndex * stepSize;

                            xStage.SetMoveAbsolutePosition(xPos);
                            xStage.MoveAbsolute(60000);
                            while (xStage.Status.IsInMotion) Thread.Sleep(100);

                            Invoke(new Action(() =>
                                logTextBox.AppendText($"Moved to (X={xPos}, Y={yPos}) mm\r\n")
                            ));
                            positionCounter++;
                            TimeSpan elapsed = DateTime.Now - runStart;
                            double timeLeft = totalEstimatedTime - elapsed.TotalSeconds;
                            DateTime etaUpdate = DateTime.Now.AddSeconds(timeLeft);

                            Invoke(new Action(() =>
     logTextBox.AppendText($"⏳ ETA Updated: {etaUpdate:HH:mm:ss} (Time Left: {timeLeft:F0}s)\r\n")
 ));

                            Thread.Sleep((int)(pause * 1000));
                        }
                    }

                    Thread.Sleep((int)(cyclePauseSeconds * 1000));  // Pause between cycles

                    // Go back home at the end of each cycle
                    xStage.SetMoveAbsolutePosition(startX);
                    xStage.MoveAbsolute(60000);
                    yStage.SetMoveAbsolutePosition(starty);
                    yStage.MoveAbsolute(60000);
                    while (xStage.Status.IsInMotion || yStage.Status.IsInMotion) Thread.Sleep(100);

                    Invoke(new Action(() => logTextBox.AppendText("Returned to home.\r\n")));
                }

                // Return home at end
                xStage.SetMoveAbsolutePosition(0.0m);
                yStage.SetMoveAbsolutePosition(0.0m);
                xStage.MoveAbsolute(60000);
                yStage.MoveAbsolute(60000);
                while (xStage.Status.IsInMotion || yStage.Status.IsInMotion) Thread.Sleep(100);

                xStage.StopPolling();
                yStage.StopPolling();
                xStage.Disconnect(true);
                yStage.Disconnect(true);

                Invoke(new Action(() => logTextBox.AppendText("S-pattern motion complete!\r\n")));
            }
            catch (Exception ex)
            {
                Invoke(new Action(() => logTextBox.AppendText($"Error: {ex.Message}\r\n")));
            }
            if (xStage != null) { xStage.StopPolling(); xStage.Disconnect(true); }
            if (yStage != null) { yStage.StopPolling(); yStage.Disconnect(true); }

        }

        private void RunSingleAxisMotion(decimal stepSize, decimal startX, decimal starty, int cycles, decimal pause, decimal cyclePauseSeconds, decimal velocity, decimal acceleration, int positionsPerCycle, string comPort, string SerialX, string SerialY)
        {
            try
            {
                Invoke(new Action(() => logTextBox.AppendText("Connecting X and Y stages...\r\n")));
                DeviceManagerCLI.BuildDeviceList();

                xStage = KCubeDCServo.CreateKCubeDCServo(SerialX);
                yStage = KCubeDCServo.CreateKCubeDCServo(SerialY);

                xStage.Connect(SerialX);
                yStage.Connect(SerialY);

                xStage.LoadMotorConfiguration(SerialX);
                yStage.LoadMotorConfiguration(SerialY);

                xStage.WaitForSettingsInitialized(5000);
                yStage.WaitForSettingsInitialized(5000);

                xStage.StartPolling(250); Thread.Sleep(500); xStage.EnableDevice(); Thread.Sleep(500);
                yStage.StartPolling(250); Thread.Sleep(500); yStage.EnableDevice(); Thread.Sleep(500);

                var velParams = new VelocityParameters { MaxVelocity = velocity, Acceleration = acceleration, MinVelocity = 0 };
                xStage.SetVelocityParams(velParams);
                yStage.SetVelocityParams(velParams);

                xStage.Home(60000);
                yStage.Home(60000);
                while (xStage.Status.IsInMotion || yStage.Status.IsInMotion) Thread.Sleep(100);

                bool closePortWhenDone = false;
                if (!string.IsNullOrWhiteSpace(comPort))
                {
                    try
                    {
                        if (arduinoPort == null || !arduinoPort.IsOpen || arduinoPort.PortName != comPort)
                        {
                            try { if (arduinoPort?.IsOpen == true) arduinoPort.Close(); } catch { }

                            arduinoPort = new SerialPort(comPort, 9600)
                            {
                                // Avoid auto-reset; set true if your sketch needs DTR/RTS
                                DtrEnable = false,
                                RtsEnable = false,
                                NewLine = "\n",
                                WriteTimeout = 500,
                                ReadTimeout = 500
                            };
                            arduinoPort.Open();
                            Thread.Sleep(200);              // short settle (use ~1200ms if DTR/RTS true)
                            arduinoPort.DiscardInBuffer();
                            arduinoPort.DiscardOutBuffer();
                            try { arduinoPort.WriteLine(""); } catch { }
                            Thread.Sleep(20);

                            closePortWhenDone = true;
                            Invoke(new Action(() => logTextBox.AppendText($"[Serial] Opened {comPort}\r\n")));
                        }
                    }
                    catch (Exception ex)
                    {
                        Invoke(new Action(() => logTextBox.AppendText($"[Serial] Open failed: {ex.Message}\r\n")));
                    }
                }
                else
                {
                    Invoke(new Action(() => logTextBox.AppendText("[Serial] No COM port specified; triggering disabled.\r\n")));
                }


                xStage.SetMoveAbsolutePosition(startX);
                yStage.SetMoveAbsolutePosition(starty);
                xStage.MoveAbsolute(60000);
                yStage.MoveAbsolute(60000);
                while (xStage.Status.IsInMotion || yStage.Status.IsInMotion) Thread.Sleep(100);


                for (int cycle = 1; cycle <= cycles && !stopRequested; cycle++)
                {
                    Invoke(new Action(() => logTextBox.AppendText($"Cycle {cycle} (Single-axis)...\r\n")));

                    for (int i = 0; i < positionsPerCycle && !stopRequested; i++)
                    {
                        decimal xPos = startX + i * stepSize;

                        xStage.SetMoveAbsolutePosition(xPos);
                        xStage.MoveAbsolute(60000);
                        while (xStage.Status.IsInMotion) Thread.Sleep(100);

                        if (arduinoPort != null && arduinoPort.IsOpen)
                        {
                            try { arduinoPort.WriteLine("FIRE"); }   // change to "fire" or CRLF if your sketch requires
                            catch (Exception ex)
                            {
                                Invoke(new Action(() => logTextBox.AppendText($"[Serial] Write failed: {ex.Message}\r\n")));
                            }
                        }

                        Invoke(new Action(() => logTextBox.AppendText($"Cycle {cycle}, Dropped at Position {i + 1} → X = {xPos} mm \n")));
                        Thread.Sleep((int)(pause * 1000));
                    }

                    Thread.Sleep((int)(cyclePauseSeconds * 1000));

                    xStage.SetMoveAbsolutePosition(startX);
                    xStage.MoveAbsolute(60000);
                    yStage.SetMoveAbsolutePosition(starty);
                    yStage.MoveAbsolute(60000);
                    while (xStage.Status.IsInMotion || yStage.Status.IsInMotion) Thread.Sleep(100);

                }

                // Return home at end
                xStage.SetMoveAbsolutePosition(0.0m);
                yStage.SetMoveAbsolutePosition(0.0m);
                xStage.MoveAbsolute(60000);
                yStage.MoveAbsolute(60000);
                while (xStage.Status.IsInMotion || yStage.Status.IsInMotion) Thread.Sleep(100);

                if (closePortWhenDone && arduinoPort != null)
                {
                    try { arduinoPort.Close(); Invoke(new Action(() => logTextBox.AppendText("[Serial] Closed.\r\n"))); } catch { }
                }

                xStage.StopPolling();
                yStage.StopPolling();
                xStage.Disconnect(true);
                yStage.Disconnect(true);

                Invoke(new Action(() => logTextBox.AppendText("Finished Single Axis Run.\r\n")));
            }
            catch (Exception ex)
            {
                Invoke(new Action(() => logTextBox.AppendText($"Error: {ex.Message}\r\n")));
            }
            if (xStage != null) { xStage.StopPolling(); xStage.Disconnect(true); }
            if (yStage != null) { yStage.StopPolling(); yStage.Disconnect(true); }

        }

        private void RunSingleAxisMotion_NoTrigger(decimal stepSize, decimal startX, decimal starty, decimal cycles, decimal pause, decimal cyclePauseSeconds, decimal velocity, decimal acceleration, decimal positionsPerCycle, string SerialX, string SerialY)
        {
            try
            {
                Invoke(new Action(() => logTextBox.AppendText("Connecting X and Y stages...\r\n")));
                DeviceManagerCLI.BuildDeviceList();

                xStage = KCubeDCServo.CreateKCubeDCServo(SerialX);
                yStage = KCubeDCServo.CreateKCubeDCServo(SerialY);

                xStage.Connect(SerialX);
                yStage.Connect(SerialY);

                xStage.LoadMotorConfiguration(SerialX);
                yStage.LoadMotorConfiguration(SerialY);

                xStage.WaitForSettingsInitialized(5000);
                yStage.WaitForSettingsInitialized(5000);

                xStage.StartPolling(250); Thread.Sleep(500); xStage.EnableDevice(); Thread.Sleep(500);
                yStage.StartPolling(250); Thread.Sleep(500); yStage.EnableDevice(); Thread.Sleep(500);

                var velParams = new VelocityParameters { MaxVelocity = velocity, Acceleration = acceleration, MinVelocity = 0 };
                xStage.SetVelocityParams(velParams);
                yStage.SetVelocityParams(velParams);

                xStage.Home(60000);
                yStage.Home(60000);
                Thread.Sleep(1000);

                xStage.SetMoveAbsolutePosition(startX);
                yStage.SetMoveAbsolutePosition(starty);
                xStage.MoveAbsolute(60000);
                yStage.MoveAbsolute(60000);
                while (xStage.Status.IsInMotion || yStage.Status.IsInMotion) Thread.Sleep(100);

                for (int cycle = 1; cycle <= cycles && !stopRequested; cycle++)
                {
                    Invoke(new Action(() => logTextBox.AppendText($"Cycle {cycle} (Single-axis)...\r\n")));

                    for (int i = 0; i < positionsPerCycle && !stopRequested; i++)
                    {
                        decimal xPos = startX + i * stepSize;

                        xStage.SetMoveAbsolutePosition(xPos);
                        xStage.MoveAbsolute(60000);
                        while (xStage.Status.IsInMotion) Thread.Sleep(100);
                        Invoke(new Action(() => logTextBox.AppendText($"Cycle {cycle}, Position {i + 1} → X = {xPos} mm →\n")));
                        Thread.Sleep((int)(pause * 1000));
                    }

                    Thread.Sleep((int)(cyclePauseSeconds * 1000));

                    xStage.SetMoveAbsolutePosition(startX);
                    xStage.MoveAbsolute(60000);
                    yStage.SetMoveAbsolutePosition(starty);
                    yStage.MoveAbsolute(60000);
                    while (xStage.Status.IsInMotion || yStage.Status.IsInMotion) Thread.Sleep(100);

                }

                // Return home at end
                xStage.SetMoveAbsolutePosition(0.0m);
                yStage.SetMoveAbsolutePosition(0.0m);
                xStage.MoveAbsolute(60000);
                yStage.MoveAbsolute(60000);
                while (xStage.Status.IsInMotion || yStage.Status.IsInMotion) Thread.Sleep(100);

                xStage.StopPolling();
                yStage.StopPolling();
                xStage.Disconnect(true);
                yStage.Disconnect(true);

                Invoke(new Action(() => logTextBox.AppendText("Finished Single Axis Run.\r\n")));
            }
            catch (Exception ex)
            {
                Invoke(new Action(() => logTextBox.AppendText($"Error: {ex.Message}\r\n")));
            }
            if (xStage != null) { xStage.StopPolling(); xStage.Disconnect(true); }
            if (yStage != null) { yStage.StopPolling(); yStage.Disconnect(true); }

        }
        private void Form1_Load(object sender, EventArgs e)
        {
            motionTypeComboBox.Items.AddRange(new string[] { "S-pattern", "Diagonal", "Single-axis", "S-pattern (No Trigger)", "Diagonal (No Trigger)", "Single-axis (No Trigger)"});
            motionTypeComboBox.SelectedIndex = 0;  // Set default selection

            // Optional: Add log message to the TextBox
            logTextBox.AppendText("Ready. Select motion type and parameters.\r\n");
        }
        private void btnToggleTriggering_Click(object sender, EventArgs e)
        {
            isTriggeringEnabled = !isTriggeringEnabled;
            btnToggleTriggering.Text = isTriggeringEnabled ? "Triggering: ON" : "Triggering: OFF";
            btnToggleTriggering.BackColor = isTriggeringEnabled ? Color.LightGreen : Color.IndianRed;
        }

        private void btnToggleLooping_Click(object sender, EventArgs e)
        {
            isLoopingEnabled = !isLoopingEnabled;
            btnToggleLooping.Text = isLoopingEnabled ? "Looping: ON" : "Looping: OFF";
            btnToggleLooping.BackColor = isLoopingEnabled ? Color.LightGreen : Color.IndianRed;
        }

        private void InitializeStages()
        {
            Invoke(new Action(() => logTextBox.AppendText("Connecting X and Y stages...\r\n")));
            DeviceManagerCLI.BuildDeviceList();

            xStage = KCubeDCServo.CreateKCubeDCServo(ISerialX.Text.Trim());
            yStage = KCubeDCServo.CreateKCubeDCServo(ISerialY.Text.Trim());

            xStage.Connect(ISerialX.Text.Trim());
            yStage.Connect(ISerialY.Text.Trim());

            xStage.LoadMotorConfiguration(ISerialX.Text.Trim());
            yStage.LoadMotorConfiguration(ISerialY.Text.Trim());

            xStage.WaitForSettingsInitialized(5000);
            yStage.WaitForSettingsInitialized(5000);

            xStage.StartPolling(250); Thread.Sleep(500); xStage.EnableDevice(); Thread.Sleep(500);
            yStage.StartPolling(250); Thread.Sleep(500); yStage.EnableDevice(); Thread.Sleep(500);

            var velParams = new VelocityParameters
            {
                MaxVelocity = (decimal)(double)Velocityinput.Value,
                Acceleration = (decimal)(double)AccelerationInput.Value,
                MinVelocity = 0
            };


            xStage.SetVelocityParams(velParams);
            yStage.SetVelocityParams(velParams);

            xStage.Home(60000);
            yStage.Home(60000);
            Thread.Sleep(1000);

        }
      
        private async void btnRunCustomPath_Click(object sender, EventArgs e)
        {
            // Make sure stages exist & are connected
            if (xStage == null || yStage == null || !xStage.IsConnected || !yStage.IsConnected)
            {
                InitializeStages(); // safe to call; does BuildDeviceList/Connect/Home
            }

            stopRequestedcustom = false;
            btnRunCustomPath.Enabled = false;
            btnStop.Enabled = true;

            int totalCycles = isLoopingEnabled ? (int)cyclecountinput.Value : 1;
            decimal cyclePauseSeconds = cyclePauseInput.Value;
            decimal startX = (decimal)startXPositionInput.Value;
            decimal starty = (decimal)startYPositionInput.Value;
            string comPort = comPortTextBox.Text.Trim();

            // Ensure COM port is open once if triggering is enabled
            bool closePortAfter = false;
            if (isTriggeringEnabled)
            {
                if (string.IsNullOrWhiteSpace(comPort))
                {
                    logTextBox.AppendText("[Serial] No COM port specified. Triggering will be skipped.\r\n");
                    isTriggeringEnabled = false;
                }
                else
                {
                    try
                    {
                        if (arduinoPort == null || !arduinoPort.IsOpen || arduinoPort.PortName != comPort)
                        {
                            try { if (arduinoPort?.IsOpen == true) arduinoPort.Close(); } catch { }

                            arduinoPort = new SerialPort(comPort, 9600)
                            {
                                // Avoid auto-reset if your board supports it:
                                DtrEnable = false,     // was true
                                RtsEnable = false,     // was true
                                NewLine = "\n",
                                WriteTimeout = 500,
                                ReadTimeout = 500
                            };
                            arduinoPort.Open();

                            // Warm-up so first real FIRE isn't eaten
                            Thread.Sleep(200);                 // short settle (use ~1200ms if you keep DTR/RTS true)
                            arduinoPort.DiscardInBuffer();
                            arduinoPort.DiscardOutBuffer();
                            try { arduinoPort.WriteLine(""); } catch { }
                            Thread.Sleep(20);

                            closePortAfter = true;
                            logTextBox.AppendText($"[Serial] Opened {comPort}\r\n");
                        }
                    }
                    catch (Exception ex)
                    {
                        logTextBox.AppendText($"[Serial] Open failed: {ex.Message}\r\n");
                        isTriggeringEnabled = false;
                    }
                }
            }

            for (int cycle = 0; cycle < totalCycles; cycle++)
            {
                lblStatus.Text = $"Status: Running cycle {cycle + 1} of {totalCycles}";

                for (int i = 0; i < customPathGrid.Rows.Count; i++)
                {
                    if (stopRequestedcustom)
                    {
                        lblStatus.Text = "Status: Stopped by user";
                        btnRunCustomPath.Enabled = true;
                        btnStop.Enabled = false;
                        return;
                    }

                    var row = customPathGrid.Rows[i];
                    if (row.IsNewRow) continue;

                    // Read by NAME (must be exactly X, Y, Pause)
                    string sx = row.Cells["X"]?.Value?.ToString();
                    string sy = row.Cells["Y"]?.Value?.ToString();
                    string sp = row.Cells["Pause"]?.Value?.ToString();
                    logTextBox.AppendText($"Row {i + 1} raw values → X:'{sx}' Y:'{sy}' Pause:'{sp}'\r\n");

                    if (!decimal.TryParse(sx, out decimal x) ||
                        !decimal.TryParse(sy, out decimal y) ||
                        !decimal.TryParse(sp, out decimal pauseSec))
                    {
                        MessageBox.Show($"Invalid row data at index {i + 1}");
                        continue;
                    }

                    lblStatus.Text = $"Moving to ({x + startX}, ({y + starty}) - Row {i + 1}";
                    logTextBox.AppendText($"Row {i + 1} parsed → X={x + startX} mm, Y={y + startX} mm, Pause={pauseSec}s\r\n");

                    try
                    {
                       
                        var moveX = Task.Run(() =>
                        {
                            xStage.SetMoveAbsolutePosition(x + startX);
                            xStage.MoveAbsolute(60000);
                        });
                        var moveY = Task.Run(() =>
                        {
                            yStage.SetMoveAbsolutePosition(y + starty);
                            yStage.MoveAbsolute(60000);
                        });

                        await Task.WhenAll(moveX, moveY);
                    }
                    catch (Exception ex)
                    {
                        logTextBox.AppendText($"Move error on row {i + 1}: {ex.Message}\r\n");
                        MessageBox.Show($"Move failed on row {i + 1}: {ex.Message}");
                        btnRunCustomPath.Enabled = true;
                        btnStop.Enabled = false;
                        return;
                    }

                    if (isTriggeringEnabled && arduinoPort != null && arduinoPort.IsOpen)
                    {
                        try
                        {
                            if (cycle == 0 && i == 0) await Task.Delay(50);

                            // Match your Arduino sketch’s expected command & newline exactly:
                            arduinoPort.WriteLine("FIRE");  // or "fire" if your sketch expects lowercase
                            logTextBox.AppendText("[Serial] Sent FIRE\r\n");
                            // Optional: short settle if your device needs it
                            // await Task.Delay(5);
                        }
                        catch (Exception ex)
                        {
                            logTextBox.AppendText($"[Serial] Write failed: {ex.Message}\r\n");
                        }
                    }

                    await Task.Delay((int)(pauseSec * 1000));
                }

                // Pause between cycles
                if (cycle < totalCycles - 1 && !stopRequestedcustom)
                {
                    lblStatus.Text = $"Cycle pause... ({cyclePauseSeconds} sec)";
                    await Task.Delay((int)(cyclePauseSeconds * 1000));
                }
            }

            xStage.SetMoveAbsolutePosition(0.0m);
            yStage.SetMoveAbsolutePosition(0.0m);
            xStage.MoveAbsolute(60000);
            yStage.MoveAbsolute(60000);
            while (xStage.Status.IsInMotion || yStage.Status.IsInMotion) Thread.Sleep(100);

            xStage.StopPolling();
            yStage.StopPolling();
            xStage.Disconnect(true);
            yStage.Disconnect(true);

            if (closePortAfter && arduinoPort != null)
            {
                try { arduinoPort.Close(); logTextBox.AppendText("[Serial] Closed.\r\n"); } catch { }
            }


            Invoke(new Action(() => logTextBox.AppendText("Finished Custom Path Run.\r\n")));

            lblStatus.Text = "Status: Finished";
            btnRunCustomPath.Enabled = true;
            btnStop.Enabled = false;
        }


        private async void btngo(object sender, EventArgs e)
        {
            
            if (xStage == null || yStage == null || !xStage.IsConnected || !yStage.IsConnected)
            {
                string xSN = "27002773";
                string ySN = "27268798";

                DeviceManagerCLI.BuildDeviceList();

                xStage = KCubeDCServo.CreateKCubeDCServo(xSN);
                yStage = KCubeDCServo.CreateKCubeDCServo(ySN);

                xStage.Connect(xSN);
                yStage.Connect(ySN);

                xStage.WaitForSettingsInitialized(5000);
                yStage.WaitForSettingsInitialized(5000);

                // IMPORTANT: load motor configuration so device settings/unit converters are initialized
                xStage.LoadMotorConfiguration(xSN);
                yStage.LoadMotorConfiguration(ySN);

                xStage.StartPolling(100);
                yStage.StartPolling(100);
                xStage.EnableDevice();
                yStage.EnableDevice();
                Thread.Sleep(500);

                // Set velocity/acc once from GUI
                var vp = new VelocityParameters
                {
                    MaxVelocity = (decimal)Velocityinput.Value,
                    Acceleration = (decimal)AccelerationInput.Value,
                    MinVelocity = 0m
                };
                xStage.SetVelocityParams(vp);
                yStage.SetVelocityParams(vp);
               
            }

            try
            {
                decimal x = movexinput.Value;
                decimal y = moveyinput.Value;

                var mx = Task.Run(() => { xStage.SetMoveAbsolutePosition(x); xStage.MoveAbsolute(60000); });
                var my = Task.Run(() => { yStage.SetMoveAbsolutePosition(y); yStage.MoveAbsolute(60000); });
                await Task.WhenAll(mx, my);

                logTextBox.AppendText($"Moved to X={x:0.###} mm, Y={y:0.###} mm\r\n");
                lblStatus.Text = $"Status: At X={x:0.###}, Y={y:0.###}";
            }
            catch (Exception ex)
            {
                MessageBox.Show(ex.Message, "GO");
            }

            // Do NOT disconnect/stop polling here; keep stages ready for next GO.
        }

        private async void btnH_Click(object sender, EventArgs e)
        {
            if (xStage == null || yStage == null || !xStage.IsConnected || !yStage.IsConnected)
            {
                MessageBox.Show("Stages not connected. Please initialize first.", "Home");
                return;
            }

            lblStatus.Text = "Status: Homing both axes...";
            logTextBox.AppendText("Homing X and Y axes...\r\n");

            try
            {
                var homeX = Task.Run(() => xStage.Home(60000));
                var homeY = Task.Run(() => yStage.Home(60000));
                await Task.WhenAll(homeX, homeY);

                // Wait until both finish
                while (xStage.Status.IsInMotion || yStage.Status.IsInMotion)
                    Thread.Sleep(100);

                lblStatus.Text = "Status: Homed";
                logTextBox.AppendText("Homing complete.\r\n");
            }
            catch (Exception ex)
            {
                MessageBox.Show(ex.Message, "Home Error");
            }
        }


        private void label3_Click(object sender, EventArgs e)
        {

        }

        private void label1_Click_1(object sender, EventArgs e)
        {

        }
        private void btnStop_Click(object sender, EventArgs e)
        {
            stopRequestedcustom = true;
            lblStatus.Text = "Status: Stopping...";
        }

        private void stopButton_Click(object sender, EventArgs e)
        {
            stopRequested = true;
            logTextBox.AppendText("Stop requested by user.\r\n");

            new Thread(() =>
            {
                try
                {
                    if (xStage != null && xStage.IsConnected)
                    {
                        xStage.SetMoveAbsolutePosition(0.0m);
                        xStage.MoveAbsolute(60000);
                        while (xStage.Status.IsInMotion) Thread.Sleep(100);
                    }

                    if (yStage != null && yStage.IsConnected)
                    {
                        yStage.SetMoveAbsolutePosition(0.0m);
                        yStage.MoveAbsolute(60000);
                        while (yStage.Status.IsInMotion) Thread.Sleep(100);
                    }

                    Invoke(new Action(() => logTextBox.AppendText("Stages returned to home after stop.\r\n")));
                }
                catch (Exception ex)
                {
                    Invoke(new Action(() => logTextBox.AppendText($"Error homing stages on stop: {ex.Message}\r\n")));
                }
            }).Start();
        }

        private void cyclePauseInput_ValueChanged(object sender, EventArgs e)
        {

        }

        private void motionTypeComboBox_SelectedIndexChanged(object sender, EventArgs e)
        {

        }

        private void label7_Click(object sender, EventArgs e)
        {

        }

        private void numericUpDown1_ValueChanged(object sender, EventArgs e)
        {

        }

        private void label14_Click(object sender, EventArgs e)
        {

        }

        private void moveyinput_ValueChanged(object sender, EventArgs e)
        {

        }

        private void label21_Click(object sender, EventArgs e)
        {

        }

        private void numLinesInput_ValueChanged(object sender, EventArgs e)
        {

        }
    }
}
