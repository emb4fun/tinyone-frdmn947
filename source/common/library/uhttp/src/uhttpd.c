/*
 * Copyright (C) 2012 by egnite GmbH
 *
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 * 3. Neither the name of the copyright holders nor the names of
 *    contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * ``AS IS'' AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF
 * THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF
 * SUCH DAMAGE.
 *
 * For additional information see http://www.ethernut.de/
 */

/*!
 * $Id$
 */

#include "xmem.h"

#include <cfg/http.h>
#if !defined(HTTPD_EXCLUDE_DATE)
#include <pro/rfctime.h>
#endif
#include <pro/uhttp/utils.h>
#include <pro/uhttp/uhttpd.h>
#include <pro/uhttp/mediatypes.h>
#include <pro/uhttp/modules/mod_cgi_func.h> /* S-065: CGI permission table */

#include <stdlib.h>
#include <string.h>
#include <uhttp_io.h>
#include <fcntl.h>
#include <memdebug.h>

#include "web_sid.h"
#include "mod_api.h"
#include "ipstack.h"

#ifndef HTTP_MAX_REQUEST_SIZE
#define HTTP_MAX_REQUEST_SIZE   64
#endif

#ifndef HTTP_MAX_ARG_SIZE
#define HTTP_MAX_ARG_SIZE      1280
#endif


/*! Constant string "GET". */
const char ct_GET[] = "GET";
/*! Constant string "HEAD". */
const char ct_HEAD[] = "HEAD";
/*! Constant string "POST". */
const char ct_POST[] = "POST";
/*! Constant string "Content-Disposition". */
const char ct_Content_Disposition[] = "Content-Disposition";
/*! Constant string "Content-Type". */
const char ct_Content_Type[] = "Content-Type";
/*! Constant string "Accept-Encoding". */
const char ct_Accept_Encoding[] = "Accept-Encoding";
/*! Constant string "Authorization". */
const char ct_Authorization[] = "Authorization";
/*! Constant string "Connection". */
const char ct_Connection[] = "Connection";
/*! Constant string "close". */
const char ct_close[] = "close";
/*! Constant string "keep-alive". */
const char ct_Keep_Alive[] = "keep-alive";
/*! Constant string "Content-Length". */
const char ct_Content_Length[] = "Content-Length";
/*! Constant string "Cookie". */
const char ct_Cookie[] = "Cookie";
/*! Constant string "Host". */
const char ct_Host[] = "Host";
/*! Constant string "If-Modified-Since". */
const char ct_If_Modified_Since[] = "If-Modified-Since";
/*! Constant string "Referer". */
const char ct_Referer[] = "Referer";
/*! Constant string "User-Agent". */
const char ct_User_Agent[] = "User-Agent";
/*! Constant string "Last-Modified". */
const char ct_Last_Modified[] = "Last-Modified";
/*! Constant string "Expires". */
const char ct_Expires[] = "Expires";
/*! Constant string "Date". */
const char ct_Date[] = "Date";
/*! Constant string "Content-Encoding". */
const char ct_Content_Encoding[] = "Content-Encoding";
/*! Constant string "Location". */
const char ct_Location[] = "Location";

char *http_root_path;

static int HttpAuthValidateAll(HTTPD_SESSION *req);
HTTP_AUTH_VALIDATOR httpd_auth_validator = HttpAuthValidateAll;

static int HttpLocationRedirNone(HTTPD_SESSION *hs);
HTTP_LOC_REDIRECTOR httpd_loc_redirector = HttpLocationRedirNone;

static int HttpAuthValidateAll(HTTPD_SESSION *req)
{
    (void)req;

    return 0;
}

static int HttpLocationRedirNone(HTTPD_SESSION *hs)
{
    (void)hs;

    return -1;
}

char *HttpArgParseFirst(HTTP_REQUEST * req)
{
    req->req_argp = req->req_query;

    return HttpArgParseNext(req);
}

char *HttpArgParseNext(HTTP_REQUEST * req)
{
    char *rp = NULL;
    char *cp;
    int len;

    if (req->req_argp) {
        cp = strchr(req->req_argp, '&');
        if (cp) {
            len = (int) (cp - req->req_argp);
            cp++;
            rp = xmalloc(XM_ID_WEB, len + 1);
            if (rp) {
                memcpy(rp, req->req_argp, len);
                *(rp + len) = '\0';
            }
        } else {
            rp = xstrdup(XM_ID_WEB, req->req_argp);
        }
        req->req_argp = cp;
        if (rp) {
            cp = strchr(rp, '=');
            if (cp) {
                *cp++ = '\0';
                HttpUrlUnescape(cp);
            }
            req->req_argv = cp;
        }
        xfree(req->req_argn);
        req->req_argn = rp;
        HttpUrlUnescape(rp);
    }
    return rp;
}

char *HttpArgReadNext(HTTPD_SESSION *hs, long *avail)
{
    int bufsiz;
    int got;
    char *cp;
    char *rp = NULL;
    char *buf = NULL;

    if (*avail) {
        bufsiz = *avail > HTTP_MAX_ARG_SIZE ? HTTP_MAX_ARG_SIZE : *avail;
        buf = xmalloc(XM_ID_WEB, bufsiz + 1);
        if (buf) {
            got = StreamReadUntilChars(hs->s_stream, "&", NULL, buf, bufsiz);
            if (got > 0) {
                *avail -= got;
                rp = xstrdup(XM_ID_WEB, buf);
                xfree(hs->s_req.req_argn);
                hs->s_req.req_argn = rp;
                cp = strchr(rp, '=');
                if (cp) {
                    *cp++ = '\0';
                    HttpUrlUnescape(cp);
                    hs->s_req.req_argv = cp;
                }
                HttpUrlUnescape(rp);
            } else {
                /*
                 * S-114: EOF or broken connection - drop the remaining
                 * claimed body length so the callers' while (avail)
                 * loops terminate. Without this, a request whose
                 * Content-Length exceeds the bytes actually sent spins
                 * the handler forever (one xmalloc/xfree plus a read
                 * per iteration over a dead socket) and permanently
                 * consumes a web client task.
                 */
                *avail = 0;
            }
            xfree(buf);
        } else {
            /* S-114: allocation failure must terminate the caller loop
               as well - an unchanged *avail would spin it. */
            *avail = 0;
        }
    }
    return rp;
}

char *HttpArgValue(HTTP_REQUEST * req)
{
    return req->req_argv;
}

const char *HttpArgValueSub(const char *str, const char *name, int *len)
{
    const char *cp = str;
    size_t namelen = strlen(name);

    *len = 0;
    for (;;) {
        /* Move to the next disposition parameter. */
        cp = strchr(cp, ';');
        if (cp == NULL) {
            break;
        }
        /* Skip leading spaces. */
        while (*++cp == ' '){};
        /* Check the parameter name. */
        if (strncasecmp(cp, name, namelen) == 0) {
            cp += namelen;
            /* Skip the name. */
            while (*cp && strchr("=\";", *cp) == NULL) {
                cp++;
            }
            /* Check if we have a name/value pair. */
            if (*cp == '=') {
                /* Skip leading spaces. */
                while (*++cp == ' '){};
                /* Skip leading quote. */
                cp += *cp == '"';   /*lint !e514*/
                /* Determine the length of the value. */
                while (cp[*len] && strchr("\";", cp[*len]) == NULL) {
                    (*len)++;
                }
                break;
            }
        }
    }
    return cp;
}

int HttpParseMultipartHeader(HTTPD_SESSION *hs, const char *bnd, long *avail)
{
    int rc = -1;
    int got = 0;
    char *buf;
    char **strval;
    int bndlen = (int)strlen(bnd);

    buf = xmalloc(XM_ID_WEB, MIN(*avail, HTTP_MAX_REQUEST_SIZE) + 1);
    if (buf == NULL) {
        return -1;
    }
    xfree(hs->s_req.req_bnd_type);
    hs->s_req.req_bnd_type = NULL;
    xfree(hs->s_req.req_bnd_dispo);
    hs->s_req.req_bnd_dispo = NULL;

    while (*avail) {
        /* Read the next line, expecting a boundary. */
        got = StreamReadUntilChars(hs->s_stream, "\n", "\r", buf, MIN(*avail, HTTP_MAX_REQUEST_SIZE));
        if (got <= 0) {
            /* Broken connection. */
            break;
        }
        *avail -= got;
        if (got > bndlen && strncmp(buf, bnd, bndlen) == 0) {
            /* Found a boundary. */
            break;
        }
    }
    /* Got boundary, check if it's the last one. */
    if (got < bndlen + 2 || strncmp(buf + bndlen, "--", 2)) {
        while (*avail) {
            /* Get next header name. */
            got = StreamReadUntilChars(hs->s_stream, ":\n", "\r", buf, MIN(*avail, HTTP_MAX_REQUEST_SIZE));
            if (got <= 0) {
                /* Broken connection, stop parsing. */
                break;
            }
            *avail -= got;
            if (*buf == '\0') {
                /* Empty line marks the end of the request header. */
                rc = 0;
                break;
            }
            strval = NULL;
            if (strcasecmp(buf, ct_Content_Disposition) == 0) {
                strval = &hs->s_req.req_bnd_dispo;
            }
            else if (strcasecmp(buf, ct_Content_Type) == 0) {
                strval = &hs->s_req.req_bnd_type;
            }
            else {
                got = StreamReadUntilChars(hs->s_stream, "\n", NULL, NULL, *avail);
                if (got <= 0) {
                    break;
                }
                *avail -= got;
            }
            if (strval) {
                got = StreamReadUntilChars(hs->s_stream, "\n", "\r", buf, MIN(*avail, HTTP_MAX_REQUEST_SIZE));
                if (got <= 0) {
                    break;
                }
                *avail -= got;
                *strval = xstrdup(XM_ID_WEB, buf);
            }
        }
    }
    xfree(buf);
    return rc;
}

/*
 * S-077: documented sanity ceiling for the announced request body
 * (Content-Length). The largest legitimate body is the multipart
 * firmware/web upload - the 2 MB WEB_UPLOAD_BUFFER_SIZE plus multipart
 * framing - so the ceiling sits at twice that. Everything above is
 * answered with 413 before any handler runs; the tight per-consumer
 * bounds (WEB_JSON_MAX_BODY_SIZE for JSON, the upload path for
 * multipart) remain the primary limits.
 */
#define HTTP_MAX_BODY_SIZE  (4 * 1024 * 1024)

int HttpParseHeader(HTTPD_SESSION *hs)
{
    int got;
    char *buf;
    char *cp;

    buf = xmalloc(XM_ID_WEB, HTTP_MAX_REQUEST_SIZE + 1);
    if (buf == NULL) {
        return -1;
    }
    memset(&hs->s_req, 0, sizeof(HTTP_REQUEST));

    /* Read the first word of the request. */
    got = StreamReadUntilChars(hs->s_stream, " \n", "\r", buf, HTTP_MAX_REQUEST_SIZE);
    if (got <= 0) {
        xfree(buf);
        return -1;
    }
    /* Expect a valid method. */
    if (strcasecmp(buf, ct_GET) == 0) {
        hs->s_req.req_method = HTTP_METHOD_GET;
    }
    else if (strcasecmp(buf, ct_HEAD) == 0) {
        hs->s_req.req_method = HTTP_METHOD_HEAD;
    }
    else if (strcasecmp(buf, ct_POST) == 0) {
        hs->s_req.req_method = HTTP_METHOD_POST;
    }
    else {
        /* Method not implemented. */
        HttpSendError(hs, 501);
        xfree(buf);
        return -1;
    }

    /* Read the second word of the request. */
    got = StreamReadUntilChars(hs->s_stream, " \n", "\r", buf, HTTP_MAX_REQUEST_SIZE);
    /*
     * S-038: accept origin-form request targets only. UriUnescape() used to
     * return NULL for anything that did not start with '/', and the assignment
     * below overwrote the freshly allocated pointer with it, so every such
     * request leaked that buffer and left req_url NULL for code that assumes a
     * string (uhttpd.c strcmp's it once a session exists). Rejecting here,
     * before anything has been allocated, closes both. Absolute-form targets
     * are for proxies; this server has never accepted them.
     */
    if (*buf != '/') {
        HttpSendError(hs, 400);
        xfree(buf);
        return -1;
    }
    /* Expect a valid URI. */
    cp = strchr(buf, '?');
    if (cp) {
        *cp++ = '\0';
        hs->s_req.req_query = xstrdup(XM_ID_WEB, cp);
    }
    hs->s_req.req_url = UriUnescape(xstrdup(XM_ID_WEB, buf));

    /* Read the remaining part of the request. */
    got = StreamReadUntilChars(hs->s_stream, "\n", " \r", buf, HTTP_MAX_REQUEST_SIZE);
    /* If no HTTP version is provided, then assume HTTP/0.9. */
    if (strncasecmp(buf, "HTTP/", 5) || ('\0' == buf[5])) {
        /* S-097: a bare "HTTP/" used to read the version nibble from
           uninitialized heap memory (buf[6]); it is treated as HTTP/0.9
           now, like any request without a version. */
        hs->s_req.req_version = 0x09;
    } else {
        hs->s_req.req_version = buf[5] - '0';
        hs->s_req.req_version <<= 4;
        hs->s_req.req_version += buf[6] - '0';
    }

#if HTTP_VERSION >= 0x11 && HTTP_KEEP_ALIVE_REQ
    hs->s_req.req_connection = HTTP_CONN_KEEP_ALIVE;
#endif
    do {
        char **strval;

        /* Get next header name. */
        if (StreamReadUntilChars(hs->s_stream, ":\n", "\r", buf, HTTP_MAX_REQUEST_SIZE) <= 0) {
            /* Broken connection, stop parsing. */
            break;
        }
        if (*buf == '\0') {
            /* Empty line marks the end of the request header. */
            break;
        }
        strval = NULL;
        if (strcasecmp(buf, ct_Accept_Encoding) == 0) {
            strval = &hs->s_req.req_encoding;
        }
        else if (strcasecmp(buf, ct_Authorization) == 0) {
            strval = &hs->s_req.req_auth;
        }
#if HTTP_KEEP_ALIVE_REQ
        else if (strcasecmp(buf, ct_Connection) == 0) {
            got = StreamReadUntilChars(hs->s_stream, "\n", "\r", buf, HTTP_MAX_REQUEST_SIZE);
            if (strcasecmp(buf, ct_close) == 0) {
                hs->s_req.req_connection = HTTP_CONN_CLOSE;
            }
            else if (strcasecmp(buf, ct_Keep_Alive) == 0) {
                hs->s_req.req_connection = HTTP_CONN_KEEP_ALIVE;
            }
        }
#endif
        else if (strcasecmp(buf, ct_Content_Length) == 0) {
            got = StreamReadUntilChars(hs->s_stream, "\n", "\r", buf, HTTP_MAX_REQUEST_SIZE);
            hs->s_req.req_length = atol(buf);
            /*
             * S-001 support: a negative Content-Length used to reach
             * IP_JSON_ParseHS() intact, where (uint16_t)-1 is 65535 - a 64 kB
             * allocation for a one byte body. Clamp it to zero here.
             */
            if (hs->s_req.req_length < 0) {
                hs->s_req.req_length = 0;
            }
            /*
             * S-077: the documented sanity ceiling, rejected with 413
             * before any handler runs.
             */
            if (hs->s_req.req_length > HTTP_MAX_BODY_SIZE) {
                HttpSendError(hs, 413);
                /*
                 * HttpdClientHandler skips its per-request teardown when
                 * the parse fails, so the strings this loop has allocated
                 * so far are freed here. They are also NULLed, because
                 * TlsRedirHandler does run its teardown after a failed
                 * parse and would free them a second time. s_req was
                 * zeroed at the top of the function, so every xfree is
                 * safe.
                 */
                xfree(hs->s_req.req_url);      hs->s_req.req_url = NULL;
                xfree(hs->s_req.req_query);    hs->s_req.req_query = NULL;
                xfree(hs->s_req.req_encoding); hs->s_req.req_encoding = NULL;
                xfree(hs->s_req.req_auth);     hs->s_req.req_auth = NULL;
                xfree(hs->s_req.req_type);     hs->s_req.req_type = NULL;
                xfree(hs->s_req.req_cookie);   hs->s_req.req_cookie = NULL;
                xfree(hs->s_req.req_host);     hs->s_req.req_host = NULL;
                xfree(hs->s_req.req_agent);    hs->s_req.req_agent = NULL;
                xfree(hs->s_req.req_referer);  hs->s_req.req_referer = NULL;
                xfree(buf);
                return -1;
            }
        }
        else if (strcasecmp(buf, ct_Content_Type) == 0) {
            strval = &hs->s_req.req_type;
        }
        else if (strcasecmp(buf, ct_Cookie) == 0) {
            strval = &hs->s_req.req_cookie;
        }
        else if (strcasecmp(buf, ct_Host) == 0) {
            strval = &hs->s_req.req_host;
        }
#if !defined(HTTPD_EXCLUDE_DATE)
        else if (strcasecmp(buf, ct_If_Modified_Since) == 0) {
            got = StreamReadUntilChars(hs->s_stream, "\n", "\r", buf, HTTP_MAX_REQUEST_SIZE);
            hs->s_req.req_ims = RfcTimeParse(buf);
        }
#endif
        else if (strcasecmp(buf, ct_Referer) == 0) {
            strval = &hs->s_req.req_referer;
        }
        else if (strcasecmp(buf, ct_User_Agent) == 0) {
            strval = &hs->s_req.req_agent;
        }
        else {
            got = StreamReadUntilChars(hs->s_stream, "\n", NULL, NULL, 9999);
        }
        if (strval) {
            got = StreamReadUntilChars(hs->s_stream, "\n", "\r", buf, HTTP_MAX_REQUEST_SIZE);
            *strval = xstrdup(XM_ID_WEB, buf);
        }
    } while(1); /*lint !e506*/

    (void)got;

    xfree(buf);
    return(0);
}

int HttpRegisterRootPath(char *path)
{
    if (http_root_path) {
        xfree(http_root_path);
    }
    if (path) {
        http_root_path = xstrdup(XM_ID_WEB, path);
        if (http_root_path == NULL) {
            return -1;
        }
    } else {
        http_root_path = NULL;
    }
    return 0;
}

/*************************************************************************/
/*  ExtIsPublic                                                          */
/*                                                                       */
/*  Check if a media extension is a public extension, which must not     */
/*  be checked for a valid session. The match is token exact, with       */
/*  sentinels on both sides of every token: the previous substring       */
/*  check also matched fragments like "s" or "g", and an empty            */
/*  extension was treated as public, see S-039 in                        */
/*  security-review-findings.md.                                         */
/*                                                                       */
/*  In    : pExt                                                         */
/*  Out   : none                                                         */
/*  Return: 1 = public / 0 = must be checked                             */
/*************************************************************************/
static int ExtIsPublic (const char *pExt)
{
   static const char PubExt[] = ":bmp:css:gif:ico:jpg:js:png:svg:";
   const char *pHit;
   size_t      Len;
   int         rc = 0;

   if ((pExt != NULL) && (*pExt != '\0'))
   {
      /* Find the extension, then verify the sentinels around it */
      Len  = strlen(pExt);
      pHit = strstr(PubExt, pExt);
      while (NULL != pHit)
      {
         if ((pHit > PubExt) && (':' == pHit[-1]) && (':' == pHit[Len]))
         {
            rc = 1;
            break;
         }
         pHit = strstr(pHit + 1, pExt);
      }
   }

   return(rc);
} /* ExtIsPublic */

void HttpdClientHandler(HTTP_STREAM *sp)
{
   char *filename;
   HTTPD_SESSION *hs;
   HTTP_REQUEST *req;
   MEDIA_TYPE_ENTRY *mt;
   int err = 0;

   int      nMustRedir = 0;
   int      nSIDEntry  = -1;
   char    *pCookie    = NULL;
   uint32_t dReqPerm   = 0;
   int      nCgiReg    = 0;

   hs = xmalloc(XM_ID_WEB, sizeof(HTTPD_SESSION));
   if (hs) {
      do {
         hs->s_stream = sp;
         req = &hs->s_req;

         if (HttpParseHeader(hs)) {
            break;
         }
         req->req_sid = WebSidParseCookie(hs->s_req.req_cookie);

         if ((*httpd_auth_validator) (hs)) {
            err = 401;
         }
         else if ((*httpd_loc_redirector) (hs)) {
            /* No redirection available. */
            filename = AllocConcatStrings(HTTP_ROOT, req->req_url, NULL);
            if (filename) {
               mt = GetMediaTypeEntry(filename);

#if (_IP_WEB_SID_SUPPORT >= 1)
               /* Default user and permission */
               req->req_sid_user = NULL;
               req->req_sid_perm = 0;

               /*
                * S-057: the media type entry is checked before every
                * dereference - the old NULL test came only after this
                * block, so an unknown media type used to fault here
                * (latent through the txt fallback).
                */
               /* Check in case of htm/html */
               if ((mt != NULL) && (mt->media_subtype != NULL) && (0 == strcmp(mt->media_subtype, "html")))
               {
                  /* Check for a valid session id */
                  nSIDEntry = WebSidCheck(hs, req->req_sid, WEB_SID_HTTP);
                  if (-1 == nSIDEntry)
                  {
                     /* SID is not valid, create a cookie and redirect */
                     pCookie    = WebSidCreateCookie(hs);
                     nMustRedir = 1;
                  }
                  else
                  {
                     req->req_sid_user = (uint8_t*)WebSidGetUser(nSIDEntry);
                     req->req_sid_perm = WebSidGetPermission(nSIDEntry);

                     /* Here we have a vaild SID, check if access is granted */
                     if (0 == strcmp(req->req_url, "login.htm"))
                     {
                        nMustRedir = 0;
                     }
                     else
                     {
                        if (0 == WebSidCheckAccessGranted(hs, req->req_sid, WEB_SID_HTTP))
                        {
                           nMustRedir = 1;
                        }
                     }
                  }
               }
               /* Check in case of cgi */
               else if ((mt != NULL) && (mt->media_subtype != NULL) && (0 == strcmp(mt->media_ext, "cgi")))
               {
                  /* Check for a valid session id */
                  nSIDEntry = WebSidCheck(hs, req->req_sid, WEB_SID_CGI);
                  if (-1 == nSIDEntry)
                  {
                     /* SID is not valid, create a cookie and redirect */
                     pCookie    = WebSidCreateCookie(hs);
                     nMustRedir = 1;
                  }
                  else
                  {
                     req->req_sid_user = (uint8_t*)WebSidGetUser(nSIDEntry);
                     req->req_sid_perm = WebSidGetPermission(nSIDEntry);

                     /*
                       * S-065: central per-CGI permission table. Every
                       * registered CGI carries its required permission
                       * mask at its registration site; the check happens
                       * here for the whole CGI namespace, deny by default
                       * for unregistered names. CGI_PERM_PREAUTH replaces
                       * the former hardcoded "cgi-bin/login.cgi" exception:
                       * the SID slot must exist, but no granted session
                       * is required for this tier.
                       */
                      nCgiReg  = HttpCgiFunctionGetPermission(req->req_url, &dReqPerm);
                      if (0 == WebSidCheckAccessGranted(hs, req->req_sid, WEB_SID_CGI))
                      {
                         /* Session is not granted */
                         if ((0 != nCgiReg) && (CGI_PERM_PREAUTH == dReqPerm))
                         {
                            /* Pre-auth CGI: SID slot valid, granted not needed */
                            nMustRedir = 0;
                         }
                         else
                         {
                            nMustRedir = 1;
                         }
                      }
                      else if (0 == nCgiReg)
                      {
                         /* S-065: deny by default - CGI not registered */
                         nMustRedir = 2;
                      }
                      else if ((CGI_PERM_PREAUTH != dReqPerm) &&
                               ((req->req_sid_perm & dReqPerm) != dReqPerm))
                      {
                         /* S-065: required permission bits missing */
                         nMustRedir = 2;
                      }
                      else
                      {
                         nMustRedir = 0;
                      }
                  }
               }
               else
               {
                  /* Only the following media_ext must not be checked */
                  if ((mt != NULL) && (ExtIsPublic(mt->media_ext) != 0))
                  {
                     /* This is an allowed extension, and must not be checked */
                  }
                  else
                  {
                     if (0 == WebSidCheckAccessGranted(hs, req->req_sid, WEB_SID_HTTP))
                     {
                        nMustRedir = 1;
                     }
                  }
               }
#else
               (void)nSIDEntry;
               req->req_sid_perm = 0xFFFFFFFF;
#endif /* (_IP_WEB_SID_SUPPORT >= 1) */

               if (0 == nMustRedir)
                {
                   if (mt == NULL) {
                      err = 404;
                   } else {
                      err = mt->media_handler(hs, mt, filename);
                   }
                }
                else if (2 == nMustRedir)
                {
                   /*
                    * S-065: permission tier denied or unregistered CGI -
                    * same response shape as the in-handler denials.
                    */
                   HttpSendRedirection(hs, 303, "/403.htm", NULL);
                }
                else
                {
                #if (_IP_WEB_API_SUPPORT >= 1)
                  /*
                   * Special check for the API interface with SID support. Why for SID?
                   * Becasue with SID the variable nMustRedir can be 1.
                   */
                  char *data = strstr(filename, ":api/");

                  if (data != NULL)
                  {
                     /* Make a direct API call */
                     err = HttpApiFunctionHandler(hs, mt, data+5);
                  }
                  else
#endif
                  {
                     if (pCookie != NULL)
                     {
                        HttpSendRedirectionCookie(hs, pCookie, 303, "/login.htm", NULL);
                        xfree(pCookie);
                     }
                     else
                     {
                        HttpSendRedirection(hs, 303, "/login.htm", NULL);
                     }
                  }
               }

               xfree(filename);
            } else {
               err = 404;
            }
         }
         if (err) {
            HttpSendError(hs, err);
         }
         xfree(req->req_url);
         xfree(req->req_query);
         xfree(req->req_argp);
         xfree(req->req_argn);
         xfree(req->req_realm);
         xfree(req->req_type);
         xfree(req->req_cookie);
         xfree(req->req_auth);
         xfree(req->req_agent);
         xfree(req->req_referer);
         xfree(req->req_host);
         xfree(req->req_encoding);
         xfree(req->req_bnd_dispo);
         xfree(req->req_bnd_type);
         xfree(req->req_sid);
         xfree(req->req_sid_user);

         /*
          * There are currently problems with the "KEEP_ALIVE" option. Here the strm_ibuf
          * still contains old data and the new data has been added at the end of the old
          * data. The problem can be fixed by resetting strm_ipos and strm_ilen. However,
          * based on the current state of knowledge, it cannot be said whether this is the
          * right solution.
          */
         if (HTTP_CONN_KEEP_ALIVE == req->req_connection)
         {
            sp->strm_ipos    = 0;
            sp->strm_ilen    = 0;
            sp->strm_ibuf[0] = 0;
         }

      } while(req->req_connection == HTTP_CONN_KEEP_ALIVE);

      xfree(hs);
   }
}

/*
 * Maximum number of host names which can be registered
 * for the TLS redirection.
 */
#define HTTP_MAX_REDIRECT_HOSTS   4

static char *RedirectHostList[HTTP_MAX_REDIRECT_HOSTS];

/*************************************************************************/
/*  HttpRegisterRedirectHost                                             */
/*                                                                       */
/*  Register a host name which is allowed to be used for the TLS         */
/*  redirection. Only the registered names, and the own IP address,      */
/*  will be used for the "Location" header, see S-006 in                 */
/*  security-review-findings.md.                                         */
/*                                                                       */
/*  In    : pHost                                                        */
/*  Out   : none                                                         */
/*  Return: none                                                         */
/*************************************************************************/
void HttpRegisterRedirectHost (const char *pHost)
{
   int Index;

   if (pHost != NULL)
   {
      for (Index = 0; Index < HTTP_MAX_REDIRECT_HOSTS; Index++)
      {
         if (NULL == RedirectHostList[Index])
         {
            RedirectHostList[Index] = xstrdup(XM_ID_WEB, pHost);
            break;
         }
      }
   }
} /* HttpRegisterRedirectHost */

/*************************************************************************/
/*  GetRedirectHost                                                      */
/*                                                                       */
/*  Return the host which must be used for the TLS redirection. The      */
/*  host name from the request will be used only, if it is a known       */
/*  host, or the own IP address. In all other cases the own IP           */
/*  address will be used as a secure fallback.                           */
/*                                                                       */
/*  In    : hs, pBuffer, Size                                            */
/*  Out   : pBuffer                                                      */
/*  Return: pHost                                                        */
/*************************************************************************/
static char *GetRedirectHost (HTTPD_SESSION *hs, char *pBuffer, size_t Size)
{
   char  *pHost = NULL;
   char  *pPort;
   char   IPAddr[16];
   char   Temp[64];
   int    Index;
   size_t Len;

   if ((hs != NULL) && (hs->s_req.req_host != NULL))
   {
      /*
       * Make a local copy of the host, and cut off an optional
       * port number, like "host:80".
       */
      Len = strlen(hs->s_req.req_host);
      if (Len >= Size)
      {
         Len = Size - 1;
      }
      memcpy(pBuffer, hs->s_req.req_host, Len);
      pBuffer[Len] = 0;

      pPort = strchr(pBuffer, ':');
      if (pPort != NULL)
      {
         *pPort = 0;
      }

      /* Check the host against the own IP address */
      htoa(IP_IF_AddrGet(0), IPAddr, sizeof(IPAddr));
      if (0 == strcasecmp(pBuffer, IPAddr))
      {
         pHost = pBuffer;
      }

      /* Check the host against the registered names */
      for (Index = 0; (NULL == pHost) && (Index < HTTP_MAX_REDIRECT_HOSTS); Index++)
      {
         if (NULL != RedirectHostList[Index])
         {
            if (0 == strcasecmp(pBuffer, RedirectHostList[Index]))
            {
               pHost = pBuffer;
            }
            else
            {
               /*
                * The host will also be checked with an appended
                * ".local" suffix, this supports the host names
                * which are registered by mDNS. The host itself
                * will not be modified.
                */
               Len = strlen(RedirectHostList[Index]);
               if ((Len + 6) < sizeof(Temp))
               {
                  memcpy(Temp, RedirectHostList[Index], Len);
                  memcpy(&Temp[Len], ".local", 7);
                  if (0 == strcasecmp(pBuffer, Temp))
                  {
                     pHost = pBuffer;
                  }
               }
            }
         }
      }
   }

   if (NULL == pHost)
   {
      /* Fallback: use the own IP address */
      htoa(IP_IF_AddrGet(0), pBuffer, (int)Size);
      pHost = pBuffer;
   }

   return(pHost);
} /* GetRedirectHost */

/*
 * S-028: the product fail-closed handler. While TLS is not confirmed up
 * (gWebsTlsOk == 0 - covering a failed InitTls as well as the boot window
 * before IP_WEBS_SSLStart), every cleartext request on port 80 is answered
 * with the fixed 503 error page: no GUI, no CGI, no credentials and no
 * sessions are processed on this path. Bench builds keep the old
 * cleartext GUI fallback under IP_WEBS_TLS_FAIL_OPEN.
 */
void TlsErrorPageHandler(HTTP_STREAM *sp)
{
   HTTPD_SESSION *hs;
   HTTP_REQUEST *req;

   hs = xmalloc(XM_ID_WEB, sizeof(HTTPD_SESSION));
   if (hs) {
      do {
         hs->s_stream = sp;
         req = &hs->s_req;

         if (HttpParseHeader(hs) == 0) {
            /* S-028: the fixed 503 error page; the response forces the
               connection closed and S-095 carries the correct
               Content-Length. */
            HttpSendError(hs, 503);
            s_flush(sp);
         }
         xfree(req->req_url);
         xfree(req->req_query);
         xfree(req->req_argp);
         xfree(req->req_argn);
         xfree(req->req_realm);
         xfree(req->req_type);
         xfree(req->req_cookie);
         xfree(req->req_auth);
         xfree(req->req_agent);
         xfree(req->req_referer);
         xfree(req->req_host);
         xfree(req->req_encoding);
         xfree(req->req_bnd_dispo);
         xfree(req->req_bnd_type);
         xfree(req->req_sid);
         xfree(req->req_sid_user);
      } while(req->req_connection == HTTP_CONN_KEEP_ALIVE);

      xfree(hs);
   }
}

void TlsRedirHandler(HTTP_STREAM *sp)
{
   HTTPD_SESSION *hs;
   HTTP_REQUEST *req;

   hs = xmalloc(XM_ID_WEB, sizeof(HTTPD_SESSION));
   if (hs) {
      do {
         hs->s_stream = sp;
         req = &hs->s_req;

         if (HttpParseHeader(hs) == 0) {
            char   HostBuffer[64];
            char  *pHost;

            /*
             * Only a known host, or the own IP address, will be used
             * for the redirection, see S-006 in security-review-findings.md.
             */
            pHost = GetRedirectHost(hs, HostBuffer, sizeof(HostBuffer));
            HttpSendRedirection(hs, 307, "https://", pHost, "/", req->req_url, NULL);
            //HttpSendError(hs, 404);
            s_flush(sp);
         }
         xfree(req->req_url);
         xfree(req->req_query);
         xfree(req->req_argp);
         xfree(req->req_argn);
         xfree(req->req_realm);
         xfree(req->req_type);
         xfree(req->req_cookie);
         xfree(req->req_auth);
         xfree(req->req_agent);
         xfree(req->req_referer);
         xfree(req->req_host);
         xfree(req->req_encoding);
         xfree(req->req_bnd_dispo);
         xfree(req->req_bnd_type);
         xfree(req->req_sid);
         xfree(req->req_sid_user);
      } while(req->req_connection == HTTP_CONN_KEEP_ALIVE);

      xfree(hs);
   }
}
