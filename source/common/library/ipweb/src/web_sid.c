/**************************************************************************
*  Copyright (c) 2019 by Michael Fischer (www.emb4fun.de).
*  All rights reserved.
*
*  Redistribution and use in source and binary forms, with or without 
*  modification, are permitted provided that the following conditions 
*  are met:
*  
*  1. Redistributions of source code must retain the above copyright 
*     notice, this list of conditions and the following disclaimer.
*
*  2. Redistributions in binary form must reproduce the above copyright
*     notice, this list of conditions and the following disclaimer in the 
*     documentation and/or other materials provided with the distribution.
*
*  3. Neither the name of the author nor the names of its contributors may 
*     be used to endorse or promote products derived from this software 
*     without specific prior written permission.
*
*  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS 
*  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT 
*  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS 
*  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL 
*  THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, 
*  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, 
*  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS 
*  OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED 
*  AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, 
*  OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF 
*  THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF 
*  SUCH DAMAGE.
*
***************************************************************************
*  History:
*
*  09.03.2019  mifi  First Version.
**************************************************************************/
#define __WEB_SID_C__

/*=======================================================================*/
/*  Includes                                                             */
/*=======================================================================*/

#include <string.h>
#include <stdlib.h>
#include "tal.h"
#include "tcts.h"
#include "ipweb.h"
#include "xmem.h"
#include "lwip/api.h"
#include "lwip/priv/sockets_priv.h"

#if (_IP_WEB_SID_SUPPORT >= 1)

/*=======================================================================*/
/*  Extern                                                               */
/*=======================================================================*/

/*=======================================================================*/
/*  All Structures and Common Constants                                  */
/*=======================================================================*/

/*
 * The login is blocked after X incorrect entries
 */
#if !defined(IP_WEB_SID_LOGIN_ERROR_CNT_MAX)
#define _LOGIN_ERROR_CNT_MAX     3
#else
#define _LOGIN_ERROR_CNT_MAX     IP_WEB_SID_LOGIN_ERROR_CNT_MAX
#endif

/*
 * The login is blocked for X seconds
 */
#if !defined(IP_WEB_SID_LOGIN_TIMEOUT_SEC)
#define _LOGIN_TIMEOUT_SEC       60
#else
#define _LOGIN_TIMEOUT_SEC       IP_WEB_SID_LOGIN_TIMEOUT_SEC
#endif 

/*
 * The page is locked after X seconds of inactivity.
 */
#if !defined(IP_WEB_SID_TIMEOUT_SEC)
#define _SID_TIMEOUT_SEC         (3*60)
#else
#define _SID_TIMEOUT_SEC         (1*IP_WEB_SID_TIMEOUT_SEC)
#endif


#define SID_START                "sid="
#define SID_LEN                  32
#define SID_COOKIE_SIZE          90

#define SID_LIST_CNT             8

typedef struct _sid_
{
   int      nUserIndex;
   uint32_t dIPAddr;
   uint32_t dLastAccessTimeSec;
   int      nAccessGranted;
   int      nSetupAllowed;                 /* S-041: session passed the first-user console PIN gate */
   uint32_t dPermission;
   char      StrSID[SID_LEN+1];           /* Add 1 for zero termination */    
} sid_t;

/*=======================================================================*/
/*  Definition of all global Data                                        */
/*=======================================================================*/

/*=======================================================================*/
/*  Definition of all local Data                                         */
/*=======================================================================*/

static sid_t  SIDList[SID_LIST_CNT];

/*
 * S-009: per-IP login lockout table. The old global counter
 * (3 failures -> 60 s block for everyone) let any LAN host lock
 * out the admin; the block is now tracked per source IP.
 */
#define IP_LOCK_LIST_CNT   8

typedef struct _ip_lock_
{
   uint32_t dIPAddr;            /* 0 = entry free */
   uint32_t dErrorCnt;
   uint32_t dBlockStartTime;    /* seconds, 0 = not blocked */
} ip_lock_t;

static ip_lock_t IPLockList[IP_LOCK_LIST_CNT];

/*=======================================================================*/
/*  Definition of all local Procedures                                   */
/*=======================================================================*/

/*************************************************************************/
/*  FindSIDEntry                                                         */
/*                                                                       */
/*  Find the session id for the given address, or a free entry.          */
/*                                                                       */
/*  In    : dIPAddr                                                      */
/*  Out   : none                                                         */
/*  Return: pSIDEntry                                                    */
/*************************************************************************/
static sid_t *FindSIDEntry (uint32_t dIPAddr, int *pIndex)
{
   sid_t   *pSIDEntry = NULL;
   int      nIndex;
   uint32_t dSecTime;
   
   /* 
    * Invalidate all entries with timeout first 
    */
   dSecTime = OS_TimeGetSeconds();
    
   for(nIndex = 0; nIndex < SID_LIST_CNT; nIndex++)
   {
      /* check if entry is in use */
      if (SIDList[nIndex].dIPAddr != 0)
      {
         /* Check timeout */
         if (OS_TEST_TIMEOUT(dSecTime, SIDList[nIndex].dLastAccessTimeSec, _SID_TIMEOUT_SEC))
         {
            /* Timeout => not valid anymore */
            SIDList[nIndex].dIPAddr        = 0;
            SIDList[nIndex].nAccessGranted = 0;
         }
      }    
   }
   
   /* 
    * Check if the ip address is used 
    */
   for(nIndex = 0; nIndex < SID_LIST_CNT; nIndex++)
   {
      if (dIPAddr == SIDList[nIndex].dIPAddr)
      {
         *pIndex   = nIndex;
         pSIDEntry = &SIDList[nIndex];
         break;
      }
   }
   
   /* 
    * Check for a free entry search 
    */
   if (NULL == pSIDEntry)
   {
      for(nIndex = 0; nIndex < SID_LIST_CNT; nIndex++)
      {
         if (0 == SIDList[nIndex].dIPAddr)
         {
            *pIndex   = nIndex;
            pSIDEntry = &SIDList[nIndex];
            break;
         }
      }
   }

   /*
    * S-142: no free entry - evict instead of returning NULL. The 8-entry
    * table used to refuse new sessions until one aged out (up to the idle
    * timeout), a pre-auth login lockout for new visitors once 8 source IPs
    * hold live sessions. Eviction order: the oldest ANONYMOUS entry first
    * (its owner just gets a fresh session on the next contact), then the
    * entry with the oldest last-access time. CreateSID regenerates the
    * returned entry in place.
    */
   if (NULL == pSIDEntry)
   {
      sid_t *pAnon   = NULL;
      sid_t *pOldest = NULL;

      for (nIndex = 0; nIndex < SID_LIST_CNT; nIndex++)
      {
         if (0 == SIDList[nIndex].nAccessGranted)
         {
            if ((NULL == pAnon) ||
                OS_TEST_TIMEOUT(pAnon->dLastAccessTimeSec, SIDList[nIndex].dLastAccessTimeSec, 1))
            {
               pAnon = &SIDList[nIndex];
            }
         }

         if ((NULL == pOldest) ||
             OS_TEST_TIMEOUT(pOldest->dLastAccessTimeSec, SIDList[nIndex].dLastAccessTimeSec, 1))
         {
            pOldest = &SIDList[nIndex];
         }
      }

      pSIDEntry = (pAnon != NULL) ? pAnon : pOldest;

      if (pSIDEntry != NULL)
      {
         *pIndex = (int)(pSIDEntry - &SIDList[0]);
      }
   }

   return(pSIDEntry);
} /* FindSIDEntry */

/*************************************************************************/
/*  IPLockGet                                                            */
/*                                                                       */
/*  S-009: find the per-IP lockout entry; take a free one or evict the  */
/*  oldest block if the table is full.                                   */
/*                                                                       */
/*  In    : dIPAddr                                                      */
/*  Out   : none                                                         */
/*  Return: pEntry / NULL if the address is invalid                      */
/*************************************************************************/
static ip_lock_t *IPLockGet (uint32_t dIPAddr)
{
   ip_lock_t *pEntry;
   ip_lock_t *pFree   = NULL;
   ip_lock_t *pOldest = NULL;
   int        nIndex;

   if (0 == dIPAddr)
   {
      return(NULL);
   }

   for (nIndex = 0; nIndex < IP_LOCK_LIST_CNT; nIndex++)
   {
      pEntry = &IPLockList[nIndex];

      if (dIPAddr == pEntry->dIPAddr)
      {
         return(pEntry);
      }

      if (0 == pEntry->dIPAddr)
      {
         if (NULL == pFree)
         {
            pFree = pEntry;
         }
      }
      else if ((NULL == pOldest) || (pEntry->dBlockStartTime < pOldest->dBlockStartTime))
      {
         pOldest = pEntry;
      }
   }

   /* Not in the table: take a free entry or evict the oldest block. */
   pEntry = pFree;
   if (NULL == pEntry)
   {
      pEntry = pOldest;
   }
   if (NULL != pEntry)
   {
      pEntry->dIPAddr         = dIPAddr;
      pEntry->dErrorCnt       = 0;
      pEntry->dBlockStartTime = 0;
   }

   return(pEntry);
} /* IPLockGet */

/*************************************************************************/
/*  IPLockBlocked                                                        */
/*                                                                       */
/*  S-009: is the entry blocked and is the block still active? The       */
/*  timeout is evaluated here so a client which only posts to the CGI    */
/*  does not stay blocked forever (see S-042).                           */
/*                                                                       */
/*  In    : pEntry                                                       */
/*  Out   : none                                                         */
/*  Return: 1 = blocked / 0 = not blocked                                */
/*************************************************************************/
static int IPLockBlocked (ip_lock_t *pEntry)
{
   int nBlocked = 0;

   if ((NULL != pEntry) && (pEntry->dErrorCnt >= _LOGIN_ERROR_CNT_MAX))
   {
      if (OS_TEST_TIMEOUT(OS_TimeGetSeconds(), pEntry->dBlockStartTime, _LOGIN_TIMEOUT_SEC))
      {
         /* Block expired, lift it */
         pEntry->dErrorCnt       = 0;
         pEntry->dBlockStartTime = 0;
      }
      else
      {
         nBlocked = 1;
      }
   }

   return(nBlocked);
} /* IPLockBlocked */

/*************************************************************************/
/*  CheckUserPassword                                                    */
/*                                                                       */
/*  Check if User/Password is valid.                                     */
/*                                                                       */
/*  In    : dIPAddr, pUser, pPassword, pPermission                        */
/*  Out   : pPermission                                                  */
/*  Return: -1 == invalid / all other = valid                            */
/*************************************************************************/
static int CheckUserPassword (uint32_t dIPAddr, char *pUser, char *pPassword, uint32_t *pPermission)
{
   int        nValid;
   ip_lock_t *pLock;

   /* Check for valid user/password combination */
   nValid = WebUserCheckUserPassword(pUser, pPassword, pPermission);

   /*
    * S-009: the error counter and the block are per source IP -
    * the old global counter let any LAN host lock out the admin.
    */
   pLock = IPLockGet(dIPAddr);

   /* In case of an error increase the error counter */
   if ((-1 == nValid) && (NULL != pLock) && (pLock->dErrorCnt < _LOGIN_ERROR_CNT_MAX))
   {
      pLock->dErrorCnt++;
      if (_LOGIN_ERROR_CNT_MAX == pLock->dErrorCnt)
      {
         /* To many login error, block login for the next _LOGIN_TIMEOUT_SEC */
         pLock->dBlockStartTime = OS_TimeGetSeconds();
      }
   }

   /* For security, if login is blocked for this IP, invalidate the result again */
   if (1 == IPLockBlocked(pLock))
   {
      nValid = -1;
   }

   /* If no login error, clear error count */
   if ((NULL != pLock) && (nValid != -1))
   {
      pLock->dErrorCnt       = 0;
      pLock->dBlockStartTime = 0;
   }

   return(nValid);
} /* CheckUserPassword */

/*************************************************************************/
/*  CheckUserPasswordTOTP                                                */
/*                                                                       */
/*  Check if User/Password/Code is valid.                                */
/*                                                                       */
/*  In    : dIPAddr, pUser, pPassword, pPermission, dCode                */
/*  Out   : pPermission                                                  */
/*  Return: -1 == invalid / all other = valid                            */
/*************************************************************************/
static int CheckUserPasswordTOTP (uint32_t dIPAddr, char *pUser, char *pPassword, uint32_t *pPermission, uint32_t dCode)
{
   int        nValid;
   ip_lock_t *pLock;

   /* Check for valid user/password combination */
   nValid = WebUserCheckUserPasswordTOTP(pUser, pPassword, pPermission, dCode);

   /*
    * S-009: the error counter and the block are per source IP -
    * the old global counter let any LAN host lock out the admin.
    */
   pLock = IPLockGet(dIPAddr);

   /* In case of an error increase the error counter */
   if ((-1 == nValid) && (NULL != pLock) && (pLock->dErrorCnt < _LOGIN_ERROR_CNT_MAX))
   {
      pLock->dErrorCnt++;
      if (_LOGIN_ERROR_CNT_MAX == pLock->dErrorCnt)
      {
         /* To many login error, block login for the next _LOGIN_TIMEOUT_SEC */
         pLock->dBlockStartTime = OS_TimeGetSeconds();
      }
   }

   /* For security, if login is blocked for this IP, invalidate the result again */
   if (1 == IPLockBlocked(pLock))
   {
      nValid = -1;
   }

   /* If no login error, clear error count */
   if ((NULL != pLock) && (nValid != -1))
   {
      pLock->dErrorCnt       = 0;
      pLock->dBlockStartTime = 0;
   }

   return(nValid);
} /* CheckUserPasswordTOTP */

/*************************************************************************/
/*  CreateSID                                                            */
/*                                                                       */
/*  Create a SID for he given IP address.                                */
/*                                                                       */
/*  In    : dIPAddr                                                      */
/*  Out   : none                                                         */
/*  Return: pSessionID                                                   */
/*************************************************************************/
static char *CreateSID (uint32_t dIPAddr)
{
   char         *pSessionID = NULL;
   sid_t        *pSIDEntry;
   int           nIndex;
   char           Hex[3];
   uint8_t        Nonce[(SID_LEN/2)];   /* S-120: was function-static - all web client tasks shared the buffer and concurrent logins raced on it */
   
   pSIDEntry = FindSIDEntry(dIPAddr, &nIndex);
   if (pSIDEntry != NULL)
   {   
      /*
       * Create SID
       */
      tal_CPURngHardwarePoll(Nonce, sizeof(Nonce));
      
      pSIDEntry->dIPAddr            = dIPAddr;
      pSIDEntry->dLastAccessTimeSec = OS_TimeGetSeconds();
      pSIDEntry->nAccessGranted     = 0;
      pSIDEntry->nSetupAllowed      = 0;   /* S-041: new session, PIN gate not passed */

      /* Save index in the first 2 digits */
      sprintf(pSIDEntry->StrSID, "%02X", nIndex);
      
      /* Save the rest of the Nonce */
      for(nIndex = 0; nIndex < ((SID_LEN/2)-1); nIndex++)
      {
         sprintf(Hex, "%02X", Nonce[nIndex]);
         strcat(pSIDEntry->StrSID, Hex);
      }
      
      pSessionID = pSIDEntry->StrSID;
   }
      
   return(pSessionID);
} /* CreateSID */

/*=======================================================================*/
/*  All code exported                                                    */
/*=======================================================================*/

/*************************************************************************/
/*  WebSidInit                                                           */
/*                                                                       */
/*  In    : none                                                         */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
void WebSidInit (void)
{
   memset(SIDList,  0x00, sizeof(SIDList));

} /* WebSidInit */

/*************************************************************************/
/*  WebSidParseCookie                                                    */
/*                                                                       */
/*  Parse the cookie to retrieve the SID.                                */
/*                                                                       */
/*  In    : pCookie                                                      */
/*  Out   : none                                                         */
/*  Return: pSessionID                                                   */
/*************************************************************************/
char *WebSidParseCookie (char *pCookie)
{
   char *pStart;
   char *pSessionID = NULL;
   int   nAvail;
   
   if (pCookie != NULL)
   {
      pStart = strstr(pCookie, SID_START);
      if (pStart != NULL)
      {
         pStart += strlen(SID_START);
      
         pSessionID = xcalloc(XM_ID_WEB, 1, SID_LEN+1);
         if (pSessionID != NULL)
         {
            /*
             * Only copy as many characters as are really available.
             * A shorter cookie value must not read over the end of
             * the cookie string, see S-004 in security-review-findings.md.
             */
            nAvail = 0;
            while ((nAvail < SID_LEN) && (pStart[nAvail] != 0))
            {
               nAvail++;
            }
            memcpy(pSessionID, pStart, (size_t)nAvail);
         }   
      }
   }      
   
   return(pSessionID);
} /* WebSidParseCookie */

/*************************************************************************/
/*  WebSidCookieAttr                                                     */
/*                                                                       */
/*  Build the cookie attribute string for the given session connection:  */
/*  "; HttpOnly; SameSite=Lax; Path=/" plus "; Secure" on a TLS          */
/*  connection (S-113). Used by WebSidCreateCookie() and by the logout   */
/*  clearing-cookie path, so both share one attribute constructor        */
/*  (S-121).                                                             */
/*                                                                       */
/*  In    : hs, pAttr, Size                                              */
/*  Out   : pAttr                                                        */
/*  Return: none                                                         */
/*************************************************************************/
void WebSidCookieAttr (HTTPD_SESSION *hs, char *pAttr, size_t Size)
{
   int is_ssl = 0;

   /*
    * S-113: the cookie is marked Secure when it is issued on a TLS
    * connection, so a browser never returns the session id over plain
    * HTTP (downgrade protection, together with the HSTS fix in
    * responses.c). A session issued on a cleartext connection (TLS
    * init failed, see S-028) stays usable in that degraded mode.
    * Same per-connection check as HttpSendStreamHeaderTop() (S-037).
    */
   if (1 == IP_WEBS_IsRunnungSSL())
   {
      struct lwip_sock *pSock = lwip_socket_dbg_get_socket(hs->s_stream->strm_csock);
      if ((pSock != NULL) && (pSock->conn != NULL) && (pSock->conn->ssl != NULL))
      {
         is_ssl = 1;
      }
   }

   if (1 == is_ssl)
   {
      snprintf(pAttr, Size, "; HttpOnly; SameSite=Lax; Path=/; Secure");
   }
   else
   {
      snprintf(pAttr, Size, "; HttpOnly; SameSite=Lax; Path=/");
   }
} /* WebSidCookieAttr */

/*************************************************************************/
/*  WebSidCreateCookie                                                   */
/*                                                                       */
/*  Create a cookie for the given session.                               */
/*                                                                       */
/*  In    : hs                                                           */
/*  Out   : none                                                         */
/*  Return: pCookie                                                      */
/*************************************************************************/
char *WebSidCreateCookie (HTTPD_SESSION *hs)
{
   char    *pCookie;
   char    *pSessionID;
   char     Attr[48];
   uint32_t dSrcIP;
   
   /* Get source IP address */   
   dSrcIP = hs->s_stream->strm_caddr.sin_addr.s_addr;
   
   pCookie = xmalloc(XM_ID_WEB, SID_COOKIE_SIZE);
   if (pCookie != NULL)
   {
      pSessionID = CreateSID(dSrcIP);
      if (pSessionID != NULL)
      {
         /* S-113/S-121: one shared attribute constructor, Secure on TLS. */
         WebSidCookieAttr(hs, Attr, sizeof(Attr));
         snprintf(pCookie, SID_COOKIE_SIZE, "%s%s%s",
                  SID_START, pSessionID, Attr);
      }
      else
      {
         xfree(pCookie);
         pCookie = NULL;
      }                      
   }   

   return(pCookie);
} /* WebSidCreateCookie */

/*************************************************************************/
/*  WebSidCheck                                                          */
/*                                                                       */
/*  Check if the SessionID is valid.                                     */
/*                                                                       */
/*  Return -1 if the SID is invalid, otherwise return the position       */ 
/*  in the SIDList.                                                      */
/*                                                                       */
/*  In    : hs, pSessionID, nIsHttp                                      */
/*  Out   : none                                                         */
/*  Return: -1 == invalid / nSIDEntry                                    */
/*************************************************************************/
int WebSidCheck (HTTPD_SESSION *hs, char *pSessionID, int nIsHttp)
{
   int      nSIDEntry = -1;
   int      nIndex;
   sid_t   *pSIDEntry = NULL;
   uint32_t dIPAddr;
   char      Hex[3];
   
   /* Get source IP address */   
   dIPAddr = hs->s_stream->strm_caddr.sin_addr.s_addr;
   
   if (pSessionID != NULL)
   {
      Hex[0] = pSessionID[0];
      Hex[1] = pSessionID[1];
      Hex[2] = 0;
      nIndex = atoi(Hex);
      
      if ((nIndex >= 0) && (nIndex < SID_LIST_CNT))  /* lower bound, S-027 */
      {
         pSIDEntry = &SIDList[nIndex];
         
         if( (dIPAddr == pSIDEntry->dIPAddr)                    &&
             (0 == memcmp(pSIDEntry->StrSID, pSessionID, SID_LEN)) )
         {      
            /* Check HTTP timeout */       
            if (OS_TEST_TIMEOUT(OS_TimeGetSeconds(), pSIDEntry->dLastAccessTimeSec, _SID_TIMEOUT_SEC))
            {
               /* Timeout => not valid anymore */
               nSIDEntry = -1;
               pSIDEntry->dIPAddr        = 0;
               pSIDEntry->nAccessGranted = 0;
            }
            else
            {
               /* Only HTTP calls retriggers => valid */
               if (WEB_SID_HTTP == nIsHttp)
               {
                  pSIDEntry->dLastAccessTimeSec = OS_TimeGetSeconds();
               }   
            
               nSIDEntry = nIndex;
            }
         }             
      }
   }
      
   return(nSIDEntry);
} /* WebSidCheck */

/*************************************************************************/
/*  WebSidCheckAccessGranted                                             */
/*                                                                       */
/*  Check if the access is granted.                                      */
/*  Return -1 if the SID is invalid, otherwise return the position       */ 
/*  in the SIDList.                                                      */
/*                                                                       */
/*  In    : hs, pSessionID, nIsHttp                                      */
/*  Out   : none                                                         */
/*  Return: 1 == granted / otherwise not granted                         */
/*************************************************************************/
int WebSidCheckAccessGranted (HTTPD_SESSION *hs, char *pSessionID, int nIsHttp)
{
   int      nGranted = 0;
   int      nIndex;
   sid_t   *pSIDEntry = NULL;
   uint32_t dIPAddr;
   char      Hex[3];
   
   (void)nIsHttp;
   
   /* Get source IP address */   
   dIPAddr = hs->s_stream->strm_caddr.sin_addr.s_addr;
   
   if (pSessionID != NULL)
   {
      Hex[0] = pSessionID[0];
      Hex[1] = pSessionID[1];
      Hex[2] = 0;
      nIndex = atoi(Hex);
      
      if ((nIndex >= 0) && (nIndex < SID_LIST_CNT))  /* lower bound, S-027 */
      {
         pSIDEntry = &SIDList[nIndex];
         
         if( (dIPAddr == pSIDEntry->dIPAddr)                       &&
             (0 == memcmp(pSIDEntry->StrSID, pSessionID, SID_LEN)) &&
             (1 == pSIDEntry->nAccessGranted)                      )
         {     
            if (OS_TEST_TIMEOUT(OS_TimeGetSeconds(), pSIDEntry->dLastAccessTimeSec, _SID_TIMEOUT_SEC))
            {
               /* Timeout => not valid anymore */
               pSIDEntry->nAccessGranted = 0;
            }
            else
            {
               nGranted = 1;
            }
         }             
      }
   }
      
   return(nGranted);
} /* WebSidCheckAccessGranted */

/*************************************************************************/
/*  WebSidCheckUserPass                                                  */
/*                                                                       */
/*  Check if User/Password combination is valid.                         */
/*                                                                       */
/*  In    : hs, pUser, pPass                                             */
/*  Out   : none                                                         */
/*  Return: 0 = not valid / 1 = valid                                    */
/*************************************************************************/
int WebSidCheckUserPass (HTTPD_SESSION *hs, char *pUser, char *pPass)
{
   int          nValid = 0;
   int          nUserPassValid;
   uint32_t     dPermission;
   int          nSIDEntry;
   sid_t       *pSIDEntry;   
   HTTP_REQUEST *req = &hs->s_req;
   
   /* Check first if the SID is valid */
   nSIDEntry = WebSidCheck(hs, req->req_sid, FALSE); 
   if (nSIDEntry != -1)
   {
      pSIDEntry = &SIDList[nSIDEntry];
   
      /* Check if User and Password are valid */
      nUserPassValid = CheckUserPassword(hs->s_stream->strm_caddr.sin_addr.s_addr, pUser, pPass, &dPermission);
      if (nUserPassValid != -1)
      {
         nValid = 1;
         pSIDEntry->nUserIndex     = nUserPassValid;
         pSIDEntry->nAccessGranted = 1;
         pSIDEntry->dPermission    = dPermission;
      }
      else
      {
         /* Not valid */
         pSIDEntry->nUserIndex     = 0;
         pSIDEntry->nAccessGranted = 0;
         pSIDEntry->dPermission    = 0;
      }
   }
   
   return(nValid);
} /* WebSidCheckUserPass */

/*************************************************************************/
/*  WebSidCheckUserPassTOTP                                              */
/*                                                                       */
/*  Check if User/Password/Code combination is valid.                    */
/*                                                                       */
/*  In    : hs, pUser, pPass, dCode                                      */
/*  Out   : none                                                         */
/*  Return: 0 = not valid / 1 = valid                                    */
/*************************************************************************/
int WebSidCheckUserPassTOTP (HTTPD_SESSION *hs, char *pUser, char *pPass, uint32_t dCode)
{
   int          nValid = 0;
   int          nUserPassValid;
   uint32_t     dPermission;
   int          nSIDEntry;
   sid_t       *pSIDEntry;   
   HTTP_REQUEST *req = &hs->s_req;
   
   /* Check first if the SID is valid */
   nSIDEntry = WebSidCheck(hs, req->req_sid, FALSE); 
   if (nSIDEntry != -1)
   {
      pSIDEntry = &SIDList[nSIDEntry];
   
      /* Check if User and Password are valid */
      nUserPassValid = CheckUserPasswordTOTP(hs->s_stream->strm_caddr.sin_addr.s_addr, pUser, pPass, &dPermission, dCode);
      if (nUserPassValid != -1)
      {
         nValid = 1;
         pSIDEntry->nUserIndex     = nUserPassValid;
         pSIDEntry->nAccessGranted = 1;
         pSIDEntry->dPermission    = dPermission;
      }
      else
      {
         /* Not valid */
         pSIDEntry->nUserIndex     = 0;
         pSIDEntry->nAccessGranted = 0;
         pSIDEntry->dPermission    = 0;
      }
   }
   
   return(nValid);
} /* WebSidCheckUserPassTOTP */

/*************************************************************************/
/*  WebSidInvalidate                                                     */
/*                                                                       */
/*  Invalidate session id if available.                                  */
/*                                                                       */
/*  In    : hs                                                           */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
void WebSidInvalidate (HTTPD_SESSION *hs)
{
   char    *pSessionID = hs->s_req.req_sid;
   sid_t   *pSIDEntry;
   uint32_t dIPAddr;
   int      nIndex;
   char      Hex[3];

   /* Get source IP address */   
   dIPAddr = hs->s_stream->strm_caddr.sin_addr.s_addr;
   
   if (pSessionID != NULL)
   {
      Hex[0] = pSessionID[0];
      Hex[1] = pSessionID[1];
      Hex[2] = 0;
      nIndex = atoi(Hex);
      
      if ((nIndex >= 0) && (nIndex < SID_LIST_CNT))  /* lower bound, S-027 */
      {
         pSIDEntry = &SIDList[nIndex];
         
         if( (dIPAddr == pSIDEntry->dIPAddr)                       &&
             (0 == memcmp(pSIDEntry->StrSID, pSessionID, SID_LEN)) )
         {
            pSIDEntry->dIPAddr        = 0;
            pSIDEntry->nAccessGranted = 0;
         }             
      }
   }
   
} /* WebSidInvalidate */

/*************************************************************************/
/*  WebSidGetPermission                                                  */
/*                                                                       */
/*  Return the permission for session.                                   */
/*                                                                       */
/*  In    : nSIDEntry                                                    */
/*  Out   : none                                                         */
/*  Return: dPermission                                                  */
/*************************************************************************/
uint32_t WebSidGetPermission (int nSIDEntry)
{
   uint32_t dPermission = 0;

   if ((nSIDEntry >= 0) && (nSIDEntry < SID_LIST_CNT))  /* lower bound, S-027 */
   {
      dPermission = SIDList[nSIDEntry].dPermission;
   }
   
   return(dPermission);
} /* WebSidGetPermission */

/*************************************************************************/
/*  WebSidGetUser                                                        */
/*                                                                       */
/*  Return the user for the session.                                     */
/*                                                                       */
/*  In    : nSIDEntry                                                    */
/*  Out   : none                                                         */
/*  Return: NULL = invalid / otherwise user pointer                      */
/*************************************************************************/
char *WebSidGetUser (int nSIDEntry)
{
   char *pUser = NULL;

   if ((nSIDEntry >= 0) && (nSIDEntry < SID_LIST_CNT))  /* lower bound, S-027 */
   {
      if (SIDList[nSIDEntry].nUserIndex != -1)
      {
         pUser = WebUserGetUser((uint8_t)SIDList[nSIDEntry].nUserIndex);
      }
   }
   
   return(pUser);
} /* WebSidGetUser */

/*************************************************************************/
/*  WebSidSetNewPass                                                     */
/*                                                                       */
/*  Set the new password if the old one match the session.               */
/*                                                                       */
/*  In    : hs, pPassUser, pPassNew                                      */
/*  Out   : none                                                         */
/*  Return: nValid < 0 = invalid / otherwise valid                       */
/*************************************************************************/
int WebSidSetNewPass (HTTPD_SESSION *hs, char *pPassUser, char *pPassNew)
{
   int    nValid = -1;
   int    nSIDEntry;
   sid_t *pSIDEntry;
         
   /* Check first if the SID is valid */
   nSIDEntry = WebSidCheck(hs, hs->s_req.req_sid, FALSE);
   if (nSIDEntry != -1)
   {
      pSIDEntry = &SIDList[nSIDEntry];
      (void)pSIDEntry;
      
      nValid = WebUserSetNewPass((char*)hs->s_req.req_sid_user, pPassUser, pPassNew);
      
      /*
       * nValid = -1: Incorrect Old Password entered
       * nValid = -2: The password does not meet the password policy requirements
       */
   }   
   
   return(nValid);
} /* WebSidSetNewPass */

/*************************************************************************/
/*  WebSidSetupAllow                                                     */
/*                                                                       */
/*  S-041: mark the session as allowed to run the first-user setup -     */
/*  called after the console setup PIN was verified. The flag is RAM     */
/*  only, bound to the session id and its IP, and it dies with the       */
/*  session entry or with the next reboot.                               */
/*                                                                       */
/*  In    : hs                                                           */
/*  Out   : none                                                         */
/*  Return: 0 = OK / -1 = no valid session                               */
/*************************************************************************/
int WebSidSetupAllow (HTTPD_SESSION *hs)
{
   int nRC = -1;
   int nSIDEntry;

   nSIDEntry = WebSidCheck(hs, hs->s_req.req_sid, WEB_SID_CGI);
   if (nSIDEntry != -1)
   {
      SIDList[nSIDEntry].nSetupAllowed = 1;
      nRC = 0;
   }

   return(nRC);
} /* WebSidSetupAllow */

/*************************************************************************/
/*  WebSidSetupAllowed                                                   */
/*                                                                       */
/*  S-041: has this session passed the console PIN gate of the          */
/*  first-user setup?                                                    */
/*                                                                       */
/*  In    : hs                                                           */
/*  Out   : none                                                         */
/*  Return: 1 = allowed / 0 = not allowed                               */
/*************************************************************************/
int WebSidSetupAllowed (HTTPD_SESSION *hs)
{
   int nAllowed = 0;
   int nSIDEntry;

   if ((hs != NULL) && (hs->s_req.req_sid != NULL))
   {
      nSIDEntry = WebSidCheck(hs, hs->s_req.req_sid, WEB_SID_CGI);
      if ((nSIDEntry != -1) && (1 == SIDList[nSIDEntry].nSetupAllowed))
      {
         nAllowed = 1;
      }
   }

   return(nAllowed);
} /* WebSidSetupAllowed */

/*************************************************************************/
/*  WebSidLoginInit                                                      */
/*                                                                       */
/*  Return the info if login must be initialize.                         */
/*                                                                       */
/*  In    : hs                                                           */
/*  Out   : none                                                         */
/*  Return: 0 = not init needed                                          */
/*         -1 = first-user setup active, PIN gate NOT passed yet         */
/*          1 = first-user setup active, PIN gate passed by this session */
/*************************************************************************/
int WebSidLoginInit (HTTPD_SESSION *hs)
{
   /*
    * S-041: the INIT state is reported per session. Without a passed
    * console PIN gate every session sees -1 and gets the PIN form;
    * after the verified PIN the session sees 1 and gets the setup
    * form.
    */
   if (0 == WebUserIsFirstUser())
   {
      return(0);
   }

#if (_IP_WEBS_IGNORE_USER_BIN_CHECK >= 1)
   /* S-041 escape hatch: the PIN gate is compiled out - every session
    * in the INIT mode goes straight to the password setup form. */
   return(1);
#else
   return(WebSidSetupAllowed(hs) ? 1 : -1);
#endif
} /* WebSidLoginInit */

/*************************************************************************/
/*  WebSidLoginInitSet                                                   */
/*                                                                       */
/*  Set the new password for the admin.                                  */
/*                                                                       */
/*  In    : hs, pNewPass                                                 */
/*  Out   : none                                                         */
/*  Return: -1 = invalid / otherwise valid                               */
/*************************************************************************/
int WebSidLoginInitSet (HTTPD_SESSION *hs, char *pNewPass)
{
   int nValid = -1;
   int nSIDEntry;
   
   if (pNewPass != NULL)
   {
      /* Check first if the SID is valid */
      nSIDEntry = WebSidCheck(hs, hs->s_req.req_sid, FALSE);
      if (nSIDEntry != -1)
      {
         /*
          * S-041: the first-user password can only be installed from a
          * session which has passed the console PIN gate before
          * (WebSidSetupAllow, set from the set_pin.cgi path). A raw
          * POST without the gate fails here, the network-only attacker
          * cannot complete the first-user setup.
          */
#if (_IP_WEBS_IGNORE_USER_BIN_CHECK >= 1)
         /* S-041 escape hatch: without the PIN gate every valid
          * session may install the first-user password. */
         nValid = 0;
         WebUserFirstUserSet(pNewPass);
#else
         if (1 == SIDList[nSIDEntry].nSetupAllowed)
         {
            nValid = 0;
            WebUserFirstUserSet(pNewPass);
         }
#endif
      }
   }      

   return(nValid);
} /* WebSidLoginInitSet */

/*************************************************************************/
/*  WebSidLoginBlocked                                                   */
/*                                                                       */
/*  Return the info if the login is blocked for the client IP.           */
/*                                                                       */
/*  In    : hs                                                           */
/*  Out   : none                                                         */
/*  Return: 1 = blocked / 0 = not blocked                                */
/*************************************************************************/
int WebSidLoginBlocked (HTTPD_SESSION *hs)
{
   ip_lock_t *pLock = NULL;

   /*
    * S-009: the block state is per source IP (the global counter is
    * gone). Evaluate the timeout here too. Otherwise the block would
    * only be lifted when the SSI variable sys_login_blocked_time is
    * evaluated, which only happens when login.htm is served. A
    * client which only posts to login.cgi would stay blocked
    * forever, see S-042 in security-review-findings.md.
    */
   if ((hs != NULL) && (hs->s_stream != NULL))
   {
      pLock = IPLockGet(hs->s_stream->strm_caddr.sin_addr.s_addr);
   }

   return(IPLockBlocked(pLock));
} /* WebSidLoginBlocked */

/*************************************************************************/
/*  WebSidLoginBlockedTime                                               */
/*                                                                       */
/*  Return the bloked timeout in seconds.                                */
/*                                                                       */
/*  In    : hs                                                           */
/*  Out   : none                                                         */
/*  Return: nBlockedTime                                                 */
/*************************************************************************/
uint32_t WebSidLoginBlockedTime (HTTPD_SESSION *hs)
{
   uint32_t   dBlockedTime = 0;
   ip_lock_t *pLock = NULL;

   /* S-009: the remaining block time is per source IP. */
   if ((hs != NULL) && (hs->s_stream != NULL))
   {
      pLock = IPLockGet(hs->s_stream->strm_caddr.sin_addr.s_addr);
   }

   if ((NULL != pLock) && (1 == IPLockBlocked(pLock)))
   {
      dBlockedTime = _LOGIN_TIMEOUT_SEC - (OS_TimeGetSeconds() - pLock->dBlockStartTime);
   }

   return(dBlockedTime);
} /* WebSidLoginBlockedTime */

/*************************************************************************/
/*  WebSidLogoutTime                                                     */
/*                                                                       */
/*  Return the logout time in seconds.                                   */
/*                                                                       */
/*  In    : none                                                         */
/*  Out   : none                                                         */
/*  Return: nBlockedTime                                                 */
/*************************************************************************/
uint32_t WebSidLogoutTime (HTTPD_SESSION *hs)
{
   HTTP_REQUEST *req;
   int32_t      nTime = 0;
   sid_t       *pSIDEntry;
   int          nIndex;
   uint32_t     dIPAddr;
   uint32_t     dSecTime;
   char          Hex[3];
   
   /*
    * The session id must be available, otherwise it must not be
    * used, see S-011 in security-review-findings.md.
    */
   if ((hs != NULL) && (hs->s_req.req_sid != NULL))
   {
      req = &hs->s_req;

      /* Get source IP address */   
      dIPAddr = hs->s_stream->strm_caddr.sin_addr.s_addr;

      Hex[0] = req->req_sid[0];
      Hex[1] = req->req_sid[1];
      Hex[2] = 0;
      nIndex = atoi(Hex);

      if ((nIndex >= 0) && (nIndex < SID_LIST_CNT))  /* lower bound, S-027 */
      {
         pSIDEntry = &SIDList[nIndex];
         
         if ((dIPAddr == pSIDEntry->dIPAddr) && (1 == pSIDEntry->nAccessGranted))
         {
            /* Check timeout */       
            dSecTime = OS_TimeGetSeconds();
            if (OS_TEST_TIMEOUT(dSecTime, pSIDEntry->dLastAccessTimeSec, _SID_TIMEOUT_SEC))
            {
               nTime = 0;
            }
            else
            {
               nTime = (int32_t)(_SID_TIMEOUT_SEC - (dSecTime - pSIDEntry->dLastAccessTimeSec));
               if (nTime < 0)
               {
                  nTime = 0;
               }
            }
         }
      }         
   }
   
   return((uint32_t)nTime);
} /* WebSidLogoutTime */

/*************************************************************************/
/*  WebSidErrorCntSet                                                    */
/*                                                                       */
/*  Change the error counter for the client IP.                           */
/*                                                                       */
/*  In    : hs, nError                                                   */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
void WebSidErrorCntSet (HTTPD_SESSION *hs, int nError)
{
   ip_lock_t *pLock = NULL;

   /* S-009: the error counter is per source IP (the global counter is gone). */
   if ((hs != NULL) && (hs->s_stream != NULL))
   {
      pLock = IPLockGet(hs->s_stream->strm_caddr.sin_addr.s_addr);
   }

   if (NULL == pLock)
   {
      return;
   }

   /* If no error, clear error count */
   if (0 == nError)
   {
      pLock->dErrorCnt       = 0;
      pLock->dBlockStartTime = 0;
   }
   else
   {
      /* In case of an error increase the error counter */
      if (pLock->dErrorCnt < _LOGIN_ERROR_CNT_MAX)
      {
         pLock->dErrorCnt++;
         if (_LOGIN_ERROR_CNT_MAX == pLock->dErrorCnt)
         {
            /* To many login error, block login for the next _LOGIN_TIMEOUT_SEC */
            pLock->dBlockStartTime = OS_TimeGetSeconds();
         }
      }
   }
} /* WebSidErrorCntSet */

#endif /* (_IP_WEB_SID_SUPPORT >= 1) */

/*** EOF ***/
