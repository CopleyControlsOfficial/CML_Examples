/** \file

CML example: a speed override on linkage moves, changed while they run

WHAT THIS EXAMPLE SHOWS
-----------------------
A machine's override knob: the operator slows a move down, pauses it, and
speeds it up again while it runs.  In CML that is two lines:

   LinkSettings::moveOverride = true    once, before the linkage is used
   link.SetOverride( k )                any time, from any thread

1 runs a move as planned, 0.5 at half speed, 0 holds it where it is.  The
moves themselves are the ordinary Linkage::MoveTo and MoveToRel.  The speed
ramps to each new override (0 to 100% in half a second by default), so it
never jumps, and every move still ends exactly where it was planned to.

It needs CML with CML-210 (the speed override).

HOW THIS EXAMPLE RUNS
---------------------
It enables the axes and makes four strokes of MOVE_DISTANCE, alternately
forward and back, so the axes end where they started:

   1  100% throughout
   2  100%, down to 30% a third of the way in, back to 100% at two thirds
   3  100%, held at 0% for one second a third of the way in, then 100%
   4  50% throughout: it takes about twice as long as stroke 1

After each stroke it prints how long the stroke took and how far each axis
ended from its target.  Each axis must be free to travel MOVE_DISTANCE
forward from where it starts, with some margin.

WHICH TRANSPORT
---------------
USE_CAN is defined just below.  LEAVE IT IN for a CANopen network; COMMENT
IT OUT for EtherCAT.  Nothing else in this file changes between the two.

A dual-axis drive is two nodes on CANopen (both axes use Amp::Init with
their own node ID) and one node with two axes on EtherCAT (Amp::Init, then
Amp::InitSubAxis).  For a single-axis drive set AXIS_COUNT to 1: a linkage
of one axis takes the override the same way.

BUILD
-----
Put this folder in the examples folder of your CML tree.  On Linux, from
this folder:

    make override

which builds the CML library first if it needs building.  Or by hand, from
the top of the CML tree:

    g++ -O2 -g -I inc -I inc/can -I inc/ecat \
        -o override examples/override/override.cpp libMotionLib.a -lpthread -lrt -ldl

On Windows, see readme.txt in this folder.  It writes override_cml.log.
*/

/***************************************************************************
 *  TRANSPORT.  Leave this defined for CANopen; comment it out for EtherCAT.
 ***************************************************************************/
#define USE_CAN

#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <chrono>

#include "CML.h"

#if defined( USE_CAN )
#  include "can/can_copley.h"        /* or can_kvaser.h, can_peak.h, ... */
#else
#  if defined( WIN32 )
#    include "ecat/ecat_winudp.h"
#  else
#    include "ecat/ecat_linux.h"
#  endif
#endif

CML_NAMESPACE_USE();

/***************************************************************************
 *  YOUR MACHINE.  These are the only lines most people need to change.
 ***************************************************************************/

/* How many axes: 2 for a dual-axis drive, 1 for a single-axis drive. */
#define AXIS_COUNT 2

#if ( AXIS_COUNT != 1 ) && ( AXIS_COUNT != 2 )
#  error "AXIS_COUNT must be 1 or 2"
#endif

#if defined( USE_CAN )

/* A dual-axis CANopen drive is two nodes.  Set both. */
static const int16 AXIS_1_NODE_ID = 1;
static const int16 AXIS_2_NODE_ID = 2;

/* CAN port and bit rate, in bits per second. */
static const char *CAN_PORT = "CAN0";
static const int32 CAN_BPS  = 1000000;

#else

/* A dual-axis EtherCAT drive is ONE node with two axes. */
static const int16 DRIVE_NODE_ID = -1;        /* -1 = first node found */

/* The NIC: on Windows the IP address the UDP transport binds to, on Linux
   the interface name. */
#  if defined( WIN32 )
static const char *ECAT_WIN_IP    = "192.168.0.33";
#  else
static const char *ECAT_INTERFACE = "eth0";
#  endif

#endif

/* Move limits along the path, in counts.  Set them from your own machine. */
static const uunit MAX_VEL = 100000;
static const uunit MAX_ACC = 500000;
static const uunit MAX_DEC = 500000;
static const uunit MAX_JRK = 5000000;

/* How far each stroke moves, in counts. */
static const uunit MOVE_DISTANCE = 100000;

/* The longest a stroke may take before the example gives up, ms. */
static const int STROKE_TIMEOUT_MS = 30000;

/***************************************************************************
 *  Helpers
 ***************************************************************************/
static void showerr( const Error *err, const char *what )
{
   if( err )
   {
      printf( "ERROR %s: %s\n", what, err->toString() );
      exit( 1 );
   }
}

static double Seconds( void )
{
   using namespace std::chrono;
   return duration<double>( steady_clock::now().time_since_epoch() ).count();
}

/* Wait until this many seconds after t0. */
static void SleepUntil( double t0, double sec )
{
   const double wait = sec - ( Seconds() - t0 );
   if( wait > 0 ) Thread::sleep( (Timeout)( wait * 1000 ) );
}

/* How far each axis ended from its target: commanded and actual. */
static void ShowEnd( Linkage &link, Amp amp[], const Point<AXIS_COUNT> &target )
{
   Point<AXIS_COUNT> cmd;
   showerr( link.GetPositionCommand( cmd ), "reading the commanded positions" );
   for( int i = 0; i < AXIS_COUNT; i++ )
   {
      uunit act = 0;
      amp[i].GetPositionActual( act );
      printf( "   axis %d ended %+.0f commanded, %+.0f actual", i + 1,
              (double)( cmd[i] - target[i] ), (double)( act - target[i] ) );
   }
   printf( "\n" );
}

/***************************************************************************/
int main( void )
{
   cml.SetLogFile( "override_cml.log" );
   cml.SetDebugLevel( LOG_EVERYTHING );

   /*-----------------------------------------------------------------------
     1.  Open the network.
    -----------------------------------------------------------------------*/
#if defined( USE_CAN )
   CopleyCAN hw( CAN_PORT );
   hw.SetBaud( CAN_BPS );
   CanOpen net;
#else
#  if defined( WIN32 )
   WinUdpEcatHardware hw( ECAT_WIN_IP );
#  else
   LinuxEcatHardware hw( ECAT_INTERFACE );
#  endif
   EtherCAT net;
#endif

   const Error *err = net.Open( hw );
   showerr( err, "opening the network" );

   /*-----------------------------------------------------------------------
     2.  The axes.  Positions are in counts.
    -----------------------------------------------------------------------*/
   Amp amp[AXIS_COUNT];
#if defined( USE_CAN )
   err = amp[0].Init( net, AXIS_1_NODE_ID );
   showerr( err, "initializing axis 1" );
#  if AXIS_COUNT > 1
   err = amp[1].Init( net, AXIS_2_NODE_ID );
   showerr( err, "initializing axis 2" );
#  endif
#else
   err = amp[0].Init( net, DRIVE_NODE_ID );
   showerr( err, "initializing axis 1" );
#  if AXIS_COUNT > 1
   err = amp[1].InitSubAxis( amp[0], 2 );
   showerr( err, "initializing axis 2" );
#  endif
#endif

   /*-----------------------------------------------------------------------
     3.  The linkage, with the speed override turned on.  This is the one
         setting the override needs; MoveTo and MoveToRel then follow
         SetOverride.
    -----------------------------------------------------------------------*/
   Linkage link;

   LinkSettings settings;
   settings.moveOverride = true;
   err = link.Configure( settings );
   showerr( err, "configuring the linkage" );

   err = link.Init( AXIS_COUNT, amp );
   showerr( err, "initializing the linkage" );

   err = link.SetMoveLimits( MAX_VEL, MAX_ACC, MAX_DEC, MAX_JRK );
   showerr( err, "setting the move limits" );

   err = link.EnableAndHold();
   showerr( err, "enabling the axes" );

   /*-----------------------------------------------------------------------
     4.  The strokes.  Each is an ordinary MoveToRel.  The override is set
         from here, at fixed times; in a real machine SetOverride is called
         from wherever the operator's knob is read, from any thread.
    -----------------------------------------------------------------------*/
   Point<AXIS_COUNT> start, target, step;
   double fullSec = 0, halfSec = 0;

   for( int stroke = 1; stroke <= 4; stroke++ )
   {
      const double dir = ( stroke % 2 ) ? 1 : -1;

      err = link.GetPositionCommand( start );
      showerr( err, "reading the axes' positions" );
      for( int i = 0; i < AXIS_COUNT; i++ )
      {
         step[i] = dir * MOVE_DISTANCE;
         target[i] = start[i] + step[i];
      }

      /* The override the stroke starts at. */
      link.SetOverride( stroke == 4 ? 0.5 : 1.0 );

      const double t0 = Seconds();
      err = link.MoveToRel( step );
      showerr( err, "starting a stroke" );

      /* Change the override while the stroke runs.  A third of stroke 1's
         time is a third of the way in at 100%. */
      const double third = fullSec / 3;
      if( stroke == 2 )
      {
         SleepUntil( t0, third );
         link.SetOverride( 0.3 );            /* slow down to 30% */
         SleepUntil( t0, 2 * third );
         link.SetOverride( 1.0 );            /* and back to 100% */
      }
      if( stroke == 3 )
      {
         SleepUntil( t0, third );
         link.SetOverride( 0.0 );            /* hold where it is */
         SleepUntil( t0, third + 1.0 );
         link.SetOverride( 1.0 );            /* and carry on */
      }

      err = link.WaitMoveDone( STROKE_TIMEOUT_MS );
      showerr( err, "waiting for a stroke" );
      const double took = Seconds() - t0;
      if( stroke == 1 ) fullSec = took;
      if( stroke == 4 ) halfSec = took;

      static const char *what[4] = { "100%", "100% -> 30% -> 100%",
                                     "100% -> held 1 s -> 100%", "50%" };
      printf( "Stroke %d, %-26s %5.2f s:", stroke, what[stroke - 1], took );
      ShowEnd( link, amp, target );
   }

   printf( "\nStroke 4 (50%%) took %.1f times as long as stroke 1 (100%%): about 2 is right.\n",
           fullSec > 0 ? halfSec / fullSec : 0 );

   /*-----------------------------------------------------------------------
     Done.  Disable the axes.
    -----------------------------------------------------------------------*/
   for( int i = 0; i < AXIS_COUNT; i++ )
   {
      const Error *dErr = amp[i].Disable();
      if( dErr ) printf( "WARNING: axis %d would not disable: %s\n", i + 1, dErr->toString() );
   }

   printf( "The whole run is in override_cml.log.\n" );
   return 0;
}
