/** \file
 * \brief Example code for Simple Open EtherCAT master for LS Xmotion APMC-FAL01AM8K Servo Drive
 *
 * Usage: simple_5_fixed IFNAME1
 * IFNAME1 is the NIC interface name, e.g. 'eth0'
 *
 * This example properly controls LS Xmotion APMC-FAL01AM8K servo drive in cyclic synchronous velocity control mode.
 * Accepts target RPM value from -3000 to +3000 as floating point.
 * Adjusted for LS Xmotion specific configuration.
 */

#include "soem/soem.h"
#include "soem/ec_type.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <math.h>

/* CiA 402 standard object dictionary entries for servo drives */
#define OD_CONTROLWORD        0x6040  /* Control Word */
#define OD_STATUSWORD         0x6041  /* Status Word */
#define OD_MODES_OF_OPERATION 0x6060  /* Modes of Operation */
#define OD_MODES_OF_OPERATION_DISP 0x6061  /* Modes of Operation Display */
#define OD_TARGET_VELOCITY    0x60FF  /* Target Velocity */
#define OD_VELOCITY_ACTUAL_VALUE 0x606C /* Velocity Actual Value */
#define OD_TORQUE_ACTUAL_VALUE 0x6077 /* Torque Actual Value */
#define OD_MAX_PROFILE_VELOCITY 0x607F /* Max Profile Velocity */
#define OD_PROFILE_VELOCITY   0x6081  /* Profile Velocity */
#define OD_END_SWITCH         0x60F2  /* Digital Inputs */
#define OD_DIGITAL_INPUTS     0x60FE  /* Digital Inputs/Outputs */

/* CiA 402 state machine control word values */
#define CW_SHUTDOWN           0x0006  /* 6: Shutdown */
#define CW_SWITCH_ON          0x0007  /* 7: Switch On */
#define CW_ENABLE_OPERATION   0x000F  /* 15: Enable Operation */
#define CW_FAULT_RESET        0x0080  /* Fault Reset */
#define CW_NEW_SET_POINT      0x0100  /* New set point (for profile position mode) */
#define CW_HALT               0x0100  /* Halt bit */
#define CW_QUICK_STOP         0x0002  /* Quick stop */

/* CiA 402 state machine status word bits */
#define SW_READY_TO_SWITCH_ON 0x0001
#define SW_SWITCHED_ON        0x0002
#define SW_OPERATION_ENABLED  0x0004
#define SW_FAULT              0x0008
#define SW_VOLTAGE_ENABLED    0x0010
#define SW_QUICK_STOP         0x0020
#define SW_SWITCH_ON_DISABLED 0x0040
#define SW_WARNING            0x0080
#define SW_REMOTE             0x0200
#define SW_TARGET_REACHED     0x0400
#define SW_INTERNAL_LIMIT     0x0800

/* CiA 402 operation modes */
#define MODE_NO_MODE          0x00
#define MODE_PROFILE_POSITION 0x01
#define MODE_VELOCITY         0x02
#define MODE_PROFILE_VELOCITY 0x03
#define MODE_PROFILE_TORQUE   0x04
#define MODE_HOMING           0x06
#define MODE_INTERPOLATED_POSITION 0x07
#define MODE_CYCLIC_SYNC_POSITION 0x08
#define MODE_CYCLIC_SYNC_VELOCITY 0x09  /* Cyclic synchronous velocity mode */
#define MODE_CYCLIC_SYNC_TORQUE 0x0A

/* Structure for PDO mapping */
typedef struct {
    uint16 statusword;
    int32 velocity_actual_value;
    int16 torque_actual_value;
    uint16 reserved_0x60B9;
    int32 reserved_0x60BA;
    uint32 digital_inputs;
} InputPdo;

typedef struct {
    uint16 controlword;
    int32 target_velocity;
    uint16 reserved_0;
    uint32 digital_outputs;
} OutputPdo;

typedef struct
{
   ecx_contextt context;
   char *iface;
   uint8 group;
   int roundtrip_time;
   uint8 map[4096];
   int slave_count;
   time_t start_time;
   int32 user_target_velocity;   /* User-specified target velocity in RPM */
} Fieldbus;

static void
fieldbus_initialize(Fieldbus *fieldbus, char *iface)
{
   /* Let's start by 0-filling `fieldbus` to avoid surprises */
   memset(fieldbus, 0, sizeof(*fieldbus));

   fieldbus->iface = iface;
   fieldbus->group = 0;
   fieldbus->roundtrip_time = 0;
   fieldbus->start_time = 0;
   fieldbus->user_target_velocity = 500;  /* Default value */
}

static int
fieldbus_roundtrip(Fieldbus *fieldbus)
{
   ecx_contextt *context;
   ec_timet start, end, diff;
   int wkc;

   context = &fieldbus->context;

   start = osal_current_time();
   ecx_send_processdata(context);
   wkc = ecx_receive_processdata(context, EC_TIMEOUTRET);
   end = osal_current_time();
   osal_time_diff(&start, &end, &diff);
   fieldbus->roundtrip_time = (int)(diff.tv_sec * 1000000 + diff.tv_nsec / 1000);

   return wkc;
}

/* Set the operation mode for the servo drive using SDO */
static boolean set_operation_mode(Fieldbus *fieldbus, uint16 slave, int8 mode)
{
   ecx_contextt *context = &fieldbus->context;
   int size = sizeof(mode);
   int wkc = ecx_SDOwrite(context, slave, OD_MODES_OF_OPERATION, 0, FALSE, size, &mode, EC_TIMEOUTRXM);
   
   if (wkc > 0) {
      printf("Successfully set operation mode to %d for slave %d\n", mode, slave);
      return TRUE;
   } else {
      printf("Failed to set operation mode for slave %d\n", slave);
      return FALSE;
   }
}

/* Set target velocity using SDO */
static boolean set_target_velocity_sdo(Fieldbus *fieldbus, uint16 slave, int32 velocity)
{
   ecx_contextt *context = &fieldbus->context;
   int size = sizeof(velocity);
   int wkc = ecx_SDOwrite(context, slave, OD_TARGET_VELOCITY, 0, FALSE, size, &velocity, EC_TIMEOUTRXM);
   
   if (wkc > 0) {
      printf("Successfully set target velocity to %d for slave %d\n", velocity, slave);
      return TRUE;
   } else {
      printf("Failed to set target velocity via SDO for slave %d\n", slave);
      return FALSE;
   }
}

/* Send control word command using SDO */
static boolean send_control_word_sdo(Fieldbus *fieldbus, uint16 slave, uint16 control_word)
{
   ecx_contextt *context = &fieldbus->context;
   int size = sizeof(control_word);
   int wkc = ecx_SDOwrite(context, slave, OD_CONTROLWORD, 0, FALSE, size, &control_word, EC_TIMEOUTRXM);
   
   if (wkc > 0) {
      return TRUE;
   } else {
      return FALSE;
   }
}

/* Request state transition in CiA 402 state machine */
static boolean request_state(Fieldbus *fieldbus, uint16 slave, uint16 target_state)
{
   ecx_contextt *context = &fieldbus->context;
   uint16 control_word = 0;
   uint16 status_word = 0;
   int size = sizeof(status_word);
   int attempts = 50;  /* 50 * 10ms = 500ms timeout */
   
   while (attempts-- > 0) {
      /* Read status word */
      ecx_SDOread(context, slave, OD_STATUSWORD, 0, FALSE, &size, &status_word, EC_TIMEOUTRXM);
      
      if ((status_word & SW_FAULT) == SW_FAULT) {
         /* Try to reset fault */
         send_control_word_sdo(fieldbus, slave, CW_FAULT_RESET);
         osal_usleep(50000);  /* 50ms */
         continue;
      }
      
      if (target_state == CW_SHUTDOWN) {
         if ((status_word & (SW_READY_TO_SWITCH_ON | SW_SWITCHED_ON | SW_OPERATION_ENABLED)) == 0) {
            return TRUE;  /* Already in desired state */
         } else if ((status_word & SW_READY_TO_SWITCH_ON) == 0) {
            control_word = CW_SHUTDOWN;
         } else {
            return TRUE;
         }
      }
      else if (target_state == CW_SWITCH_ON) {
         if ((status_word & (SW_SWITCHED_ON | SW_OPERATION_ENABLED)) == 0) {
            control_word = CW_SWITCH_ON;
         } else if ((status_word & SW_OPERATION_ENABLED) == 0) {
            control_word = CW_ENABLE_OPERATION;
         } else {
            return TRUE;
         }
      }
      else if (target_state == CW_ENABLE_OPERATION) {
         control_word = CW_ENABLE_OPERATION;
         if ((status_word & SW_OPERATION_ENABLED) != 0) {
            return TRUE;  /* Already enabled */
         }
      }
      
      send_control_word_sdo(fieldbus, slave, control_word);
      osal_usleep(10000);  /* 10ms */
   }
   
   if (attempts <= 0) {
      printf("Timeout waiting for state transition for slave %d\n", slave);
      return FALSE;
   }
   
   return TRUE;
}

static boolean
fieldbus_start(Fieldbus *fieldbus)
{
   ecx_contextt *context;
   ec_groupt *grp;
   ec_slavet *slave;
   int i;

   context = &fieldbus->context;
   grp = context->grouplist + fieldbus->group;

   printf("Initializing SOEM on '%s'... ", fieldbus->iface);
   if (!ecx_init(context, fieldbus->iface))
   {
      printf("no socket connection\n");
      return FALSE;
   }
   printf("done\n");

   printf("Finding autoconfig slaves... ");
   if (ecx_config_init(context) <= 0)
   {
      printf("no slaves found\n");
      return FALSE;
   }
   printf("%d slaves found\n", context->slavecount);
   fieldbus->slave_count = context->slavecount;

   printf("Sequential mapping of I/O... ");
   ecx_config_map_group(context, fieldbus->map, fieldbus->group);
   printf("mapped %dO+%dI bytes from %d segments",
          grp->Obytes, grp->Ibytes, grp->nsegments);
   if (grp->nsegments > 1)
   {
      /* Show how slaves are distributed */
      for (i = 0; i < grp->nsegments; ++i)
      {
         printf("%s%d", i == 0 ? " (" : "+", grp->IOsegment[i]);
      }
      printf(" slaves)");
   }
   printf("\n");

   printf("Configuring distributed clock... ");
   ecx_configdc(context);
   printf("done\n");

   printf("Waiting for all slaves in safe operational... ");
   ecx_statecheck(context, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE * 4);
   if (ecx_statecheck(context, 0, EC_STATE_SAFE_OP, EC_TIMEOUTSTATE) == EC_STATE_SAFE_OP) {
       printf("SAFEOP_STATE\n");
   } else {
       printf("Failed to reach SAFEOP_STATE\n");
       return FALSE;
   }

   printf("Setting operational state... ");
   /* Act on slave 0 (a virtual slave used for broadcasting) */
   slave = context->slavelist;
   slave->state = EC_STATE_OPERATIONAL;
   ecx_writestate(context, 0);
   /* Poll the result ten times before giving up */
   for (i = 0; i < 10; ++i)
   {
      printf(".");
      fieldbus_roundtrip(fieldbus);
      ecx_statecheck(context, 0, EC_STATE_OPERATIONAL, EC_TIMEOUTSTATE / 10);
      if (slave->state == EC_STATE_OPERATIONAL)
      {
         printf(" all slaves are now operational\n");
         break;
      }
   }

   if (slave->state != EC_STATE_OPERATIONAL) {
       printf(" failed,");
       ecx_readstate(context);
       for (i = 1; i <= context->slavecount; ++i)
       {
          slave = context->slavelist + i;
          if (slave->state != EC_STATE_OPERATIONAL)
          {
             printf(" slave %d is 0x%04X (AL-status=0x%04X %s)",
                    i, slave->state, slave->ALstatuscode,
                    ec_ALstatuscode2string(slave->ALstatuscode));
          }
       }
       printf("\n");
       return FALSE;
   }

   /* Configure each servo drive for cyclic synchronous velocity control */
   for (i = 1; i <= fieldbus->slave_count; i++) {
      printf("Configuring servo drive %d for cyclic synchronous velocity control mode (mode %d)...\n", i, MODE_CYCLIC_SYNC_VELOCITY);
      
      /* Request to enable the drive using state machine */
      if (!request_state(fieldbus, i, CW_SHUTDOWN)) {
         printf("Failed to shutdown slave %d\n", i);
         continue;
      }
      
      if (!request_state(fieldbus, i, CW_SWITCH_ON)) {
         printf("Failed to switch on slave %d\n", i);
         continue;
      }
      
      /* Set operation mode to cyclic synchronous velocity control (0x09) using SDO */
      if (!set_operation_mode(fieldbus, i, MODE_CYCLIC_SYNC_VELOCITY)) {
         printf("Failed to set operation mode to cyclic synchronous velocity for slave %d\n", i);
         continue;
      }
      
      /* Wait for mode to be set */
      osal_usleep(100000);  /* 100ms */
      
      /* Enable operation */
      if (!request_state(fieldbus, i, CW_ENABLE_OPERATION)) {
         printf("Failed to enable operation for slave %d\n", i);
         continue;
      }
      
      /* Set initial target velocity of 500 RPM */
      int32 initial_velocity = 500;  // 500 RPM as initial velocity
      if (!set_target_velocity_sdo(fieldbus, i, initial_velocity)) {
         printf("Failed to set initial target velocity for slave %d\n", i);
         continue;
      }
      
      printf("Servo drive %d is now configured for cyclic synchronous velocity control mode\n", i);
   }

   fieldbus->start_time = time(NULL);
   printf("Ready for continuous cyclic synchronous velocity control.\n");
   return TRUE;
}

static void
fieldbus_stop(Fieldbus *fieldbus)
{
   ecx_contextt *context;
   ec_slavet *slave;
   int i;

   context = &fieldbus->context;
   /* Act on slave 0 (a virtual slave used for broadcasting) */
   slave = context->slavelist;

   /* Send quick stop to all servo drives before stopping */
   for (i = 1; i <= fieldbus->slave_count; i++) {
      printf("Sending quick stop to servo drive %d...\n", i);
      send_control_word_sdo(fieldbus, i, CW_QUICK_STOP | CW_ENABLE_OPERATION);  /* Quick stop */
      osal_usleep(50000);  /* 50ms wait */
      send_control_word_sdo(fieldbus, i, 0);  /* Disable the drive */
   }

   printf("Requesting init state on all slaves... ");
   slave->state = EC_STATE_INIT;
   ecx_writestate(context, 0);
   printf("done\n");

   printf("Close socket... ");
   ecx_close(context);
   printf("done\n");
}

static boolean
fieldbus_dump(Fieldbus *fieldbus)
{
   ecx_contextt *context;
   ec_groupt *grp;
   int wkc, expected_wkc;

   context = &fieldbus->context;
   grp = context->grouplist + fieldbus->group;

   wkc = fieldbus_roundtrip(fieldbus);
   expected_wkc = grp->outputsWKC * 2 + grp->inputsWKC;
   if (wkc < expected_wkc)
   {
      printf("WKC mismatch (expected %d, got %d)\n", expected_wkc, wkc);
      return FALSE;
   }

   /* Access mapped process data for real-time control */
   // Access the first slave's process data directly using byte offsets
   if (grp->Obytes >= sizeof(OutputPdo) && grp->Ibytes >= sizeof(InputPdo) && fieldbus->slave_count >= 1) {
      OutputPdo *output = (OutputPdo*)(grp->outputs);
      InputPdo *input = (InputPdo*)(grp->inputs);

      // Maintain the operational state (control word = 15)
      output->controlword = CW_ENABLE_OPERATION;
      
      // Set target velocity to user-specified value
      output->target_velocity = fieldbus->user_target_velocity;
      
      // Calculate RPM from velocity actual value
      // The conversion factor may vary by drive model
      double actual_rpm = (input->velocity_actual_value / 1048576.0) * 60;  // Calculate as double first
      
      // Output target velocity, actual velocity (RPM), and actual torque
      printf("RPM_TARGET: %d, RPM_ACTUAL: %.1f, TQ_ACTUAL: %d\n", 
             (int)output->target_velocity, actual_rpm, input->torque_actual_value);
      
      // Flush the output to make sure it's visible immediately
      fflush(stdout);
   } else {
      // Show debug info if the condition fails
      printf("DEBUG: grp->Obytes=%u (need %u), grp->Ibytes=%u (need %u), slave_count=%d\n",
             grp->Obytes, (unsigned int)sizeof(OutputPdo), grp->Ibytes, (unsigned int)sizeof(InputPdo), fieldbus->slave_count);
      fflush(stdout);
   }
   
   return TRUE;
}

static void
fieldbus_check_state(Fieldbus *fieldbus)
{
   ecx_contextt *context;
   ec_groupt *grp;
   ec_slavet *slave;
   int i;

   context = &fieldbus->context;
   grp = context->grouplist + fieldbus->group;
   grp->docheckstate = FALSE;
   ecx_readstate(context);
   for (i = 1; i <= context->slavecount; ++i)
   {
      slave = context->slavelist + i;
      if (slave->group != fieldbus->group)
      {
         /* This slave is part of another group: do nothing */
      }
      else if (slave->state != EC_STATE_OPERATIONAL)
      {
         grp->docheckstate = TRUE;
         if (slave->state == EC_STATE_SAFE_OP + EC_STATE_ERROR)
         {
            printf("* Slave %d is in SAFE_OP+ERROR, attempting ACK\n", i);
            slave->state = EC_STATE_SAFE_OP + EC_STATE_ACK;
            ecx_writestate(context, i);
         }
         else if (slave->state == EC_STATE_SAFE_OP)
         {
            printf("* Slave %d is in SAFE_OP, change to OPERATIONAL\n", i);
            slave->state = EC_STATE_OPERATIONAL;
            ecx_writestate(context, i);
         }
         else if (slave->state > EC_STATE_NONE)
         {
            if (ecx_reconfig_slave(context, i, EC_TIMEOUTRET))
            {
               slave->islost = FALSE;
               printf("* Slave %d reconfigured\n", i);
            }
         }
         else if (!slave->islost)
         {
            ecx_statecheck(context, i, EC_STATE_OPERATIONAL, EC_TIMEOUTRET);
            if (slave->state == EC_STATE_NONE)
            {
               slave->islost = TRUE;
               printf("* Slave %d lost\n", i);
            }
         }
      }
      else if (slave->islost)
      {
         if (slave->state != EC_STATE_NONE)
         {
            slave->islost = FALSE;
            printf("* Slave %d found\n", i);
         }
         else if (ecx_recover_slave(context, i, EC_TIMEOUTRET))
         {
            slave->islost = FALSE;
            printf("* Slave %d recovered\n", i);
         }
      }
   }

   if (!grp->docheckstate)
   {
      printf("All slaves resumed OPERATIONAL\n");
   }
}

int main(int argc, char *argv[])
{
   Fieldbus fieldbus;

   if (argc != 2)
   {
      ec_adaptert *adapter = NULL;
      ec_adaptert *head = NULL;
      printf("Usage: simple_5_fixed IFNAME1\n"
             "IFNAME1 is the NIC interface name, e.g. 'eth0'\n");

      printf("\nAvailable adapters:\n");
      head = adapter = ec_find_adapters();
      while (adapter != NULL)
      {
         printf("    - %s  (%s)\n", adapter->name, adapter->desc);
         adapter = adapter->next;
      }
      ec_free_adapters(head);
      return 1;
   }

   // Prompt user for target RPM value as floating point (-3000 to +3000)
   double user_input_rpm;
   printf("Enter target RPM value (-3000.0 to +3000.0): ");
   if (scanf("%lf", &user_input_rpm) != 1) {
      printf("Invalid input. Using default value of 500.0.\n");
      user_input_rpm = 500.0;
   }
   
   // Clamp the input to the valid range
   if (user_input_rpm < -3000.0) {
       user_input_rpm = -3000.0;
       printf("Clamped to minimum value: -3000.0\n");
   } else if (user_input_rpm > 3000.0) {
       user_input_rpm = 3000.0;
       printf("Clamped to maximum value: 3000.0\n");
   }
   
   // Convert RPM to appropriate velocity units for the servo drive
   // For LS Xmotion APMC-FAL01AM8K, the conversion may be different
   // Let's use a conservative scaling factor to start with
   int32 target_velocity_units = (int32)(user_input_rpm * 100.0);  // Start with a smaller scaling factor
   
   fieldbus_initialize(&fieldbus, argv[1]);
   fieldbus.user_target_velocity = target_velocity_units;  // Set the calculated velocity value
   
   if (fieldbus_start(&fieldbus))
   {
      int i;
      printf("Running cyclic synchronous velocity control with target RPM: %.1f (%d units) - Output: Target RPM, Actual RPM, Actual Torque\n", 
             user_input_rpm, target_velocity_units);
      
      for (i = 1; i <= 500; ++i)   /* Run for 500 iterations (about 5+ seconds with 10ms sleep) */
      {
         if (!fieldbus_dump(&fieldbus))
         {
            fieldbus_check_state(&fieldbus);
         }
         osal_usleep(10000);  /* 10ms, matching Python script */
      }
      printf("Cyclic synchronous velocity control test completed.\n");
      fieldbus_stop(&fieldbus);
   } else {
      printf("Failed to start fieldbus communication.\n");
   }

   return 0;
}