#
# Copyright (c) 2025 The SPEAR Development Team. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
# Copyright (c) 2022 Intel. Licensed under the MIT License <http://opensource.org/licenses/MIT>.
#

import datetime
import getpass
import ipaddress
import json
import os
import posixpath
import pprint
import re
import shlex
import shutil
import spear
import stat
import subprocess
import sys
import time
import urllib.request
import yacs.config


#
# Helper functions shared by the tools/run_server_*_update.py scripts, which move an EC2 instance's data volumes to a
# new instance launched from a newer AMI. Every run_server_<server-type>_pre_update.py script calls
# check_aws_instance(...), then any instance-specific checks, and then write_local_output_files(...) followed by any
# instance-specific output files. Every run_server_<server-type>_update.py
# script calls read_local_output_files(...), get_aws_old_instance(...), get_aws_new_instance(...),
# check_aws_old_instance(...), retire_aws_old_instances(...), update_aws_new_instance(...), move_aws_data_volumes(...),
# update_remote_new_instance(...), finish_aws_server_update(...), and log_aws_new_instance(...) in that order, along
# with any instance-specific steps. The tools/run_server_<server-type>_create.py scripts also use these functions to
# create a new server that can be updated by these scripts, and the tools/run_server_<server-type>_destroy.py scripts
# call get_aws_resources_to_destroy(...), check_local_destroy_confirmation(...), and destroy_aws_resources(...) to
# destroy it. Every resource that a create script creates is named after the instance (e.g.,
# <aws-instance-name>-volume-data), so running a create script again finds the same resources instead of creating
# more, and a destroy script can find them.
#
# We organize this file into public functions and then private functions, and each of these into local, remote, AWS,
# and common functions. Within each section, we place functions that check, then functions that get, then functions
# that modify, each roughly in the order they are called.
#


# Each server type has its own run_server_<server-type>_pre_update.py and run_server_<server-type>_update.py
# scripts, and each instance declares its server type in ~/.spconfig (see get_remote_spconfig(...)).
_server_types = ["default", "perforce"]

# We launch the new instance with the console's default instance type, and change it to the old instance's type
# afterwards.
_launch_instance_type = "t3.micro"

_ssh_attempts = 60
_ssh_attempt_delay_seconds = 10
_poll_delay_seconds = 15
_poll_attempts = 240

# The Perforce server's dir (e.g., /opt/perforce/servers/master) must contain these subdirs, and each subdir must be the
# mount point of a data volume, so all of the server's data is moved to the new instance.
_perforce_dir = "/opt/perforce"
_perforce_server_subdirs = ["root", "archives", "journals", "logs"]

# Files that must exist on the data volumes, relative to the Perforce server's dir.
_perforce_server_files = [
    posixpath.join("root", "db.user"),
    posixpath.join("root", "db.group"),
    posixpath.join("root", "db.depot"),
    posixpath.join("root", "db.config"),
    posixpath.join("root", "db.protect"),
    posixpath.join("root", "db.counters"),
    posixpath.join("root", "db.rev"),
    posixpath.join("root", "server.id"),
    posixpath.join("journals", "journal"),
    posixpath.join("journals", "maintenance.log")]

# p4d's SSL certificate and private key, relative to the Perforce server's dir, which must be owned by the perforce
# user.
_perforce_server_ssl_dir = posixpath.join("root", "ssl")
_perforce_server_ssl_files = [
    posixpath.join(_perforce_server_ssl_dir, "certificate.txt"),
    posixpath.join(_perforce_server_ssl_dir, "privatekey.txt")]

_perforce_keyring_file = "/usr/share/keyrings/perforce.gpg"
_perforce_keyring_url = "https://package.perforce.com/perforce.pubkey"

# p4-server depends on p4-cli and p4-server-control without a version, so we install all of them with the same version
# (see install_remote_perforce_packages(...)). p4-server and p4-cli also depend on their -base packages with the same
# version, but apt would otherwise choose the newest -base packages and fail, so we specify them too.
_perforce_packages = ["p4-server", "p4-server-base", "p4-cli", "p4-cli-base", "p4-server-control"]


#
# Local (this machine)
#

def check_local_ssh(args):
    spear.log("Checking local SSH client and key...")

    ssh_path = shutil.which("ssh")
    assert ssh_path is not None
    spear.log("Found ssh: ", ssh_path)

    ssh_key = os.path.expanduser(args.ssh_key)
    assert os.path.isfile(ssh_key)

    # On macOS and Linux, ssh refuses to use a key that is readable by group or others. On Windows, the mode doesn't
    # reflect the file's ACLs, which ssh checks itself.
    if sys.platform == "win32":
        spear.log("Found SSH key: ", ssh_key)
    else:
        ssh_key_mode = stat.S_IMODE(os.stat(ssh_key).st_mode)
        spear.log(f"Found SSH key: {ssh_key} ({oct(ssh_key_mode)})")
        assert ssh_key_mode & 0o077 == 0

    spear.log("Finished checking local SSH client and key.")

# --p4-bin can be a path or a name to look up on PATH, so we use shutil.which(...) to check that it exists and is
# executable, and we use the resolved path from then on.
def check_local_p4(args):
    spear.log("Checking local p4 client...")

    p4_bin = shutil.which(os.path.expanduser(args.p4_bin))
    assert p4_bin is not None
    spear.log("Found p4: ", p4_bin)

    spear.log("Finished checking local p4 client.")

    return p4_bin

# We log in as --p4-admin-user, which checks the password, and then we run commands that require super access, so the
# log shows the Perforce server's config, users, and depots.
def check_local_perforce_connection(args, p4_bin, p4_env, p4_port, p4_password):
    spear.log(f"Checking Perforce connection from this machine to {p4_port}...")

    p4_args = {"-p": p4_port, "-u": args.p4_admin_user}
    run_local_cmd(executable=p4_bin, cmd_args={**p4_args, "login": None}, env=p4_env, input=p4_password + "\n", text=True)
    for cmd in [["info"], ["configure", "show"], ["users"], ["depots"]]:
        run_local_cmd(executable=p4_bin, cmd_args={**p4_args, **{ arg: None for arg in cmd }}, env=p4_env)

    spear.log(f"Finished checking Perforce connection from this machine to {p4_port}.")

def check_local_destroy_confirmation(args):
    confirmation = input(f"IMPORTANT: Are you sure you want to destroy the AWS instance {args.aws_instance_name}? If you are sure, type the full name of the instance here and press ENTER: ")
    if confirmation != args.aws_instance_name:
        spear.log(f"'{confirmation}' doesn't match '{args.aws_instance_name}', so we didn't destroy anything.")
    assert confirmation == args.aws_instance_name

# Each instance gets its own output dir, i.e., --local-output-dir/<aws-instance-name>.
def get_local_output_dir(args):
    assert args.aws_instance_name != ""
    assert os.sep not in args.aws_instance_name
    assert args.aws_instance_name not in [".", ".."]
    return spear.path.realpath(os.path.expanduser(args.local_output_dir), args.aws_instance_name)

# Returns the environment for running the local p4 client. With security=4, p4 rejects a plain password in P4PASSWD,
# so we remove it, and we pass the password to p4 login via stdin instead (see check_local_perforce_connection(...)).
# p4 login saves a ticket (in ~/.p4tickets by default), which p4 uses from then on.
def get_local_p4_env():
    return { key: value for key, value in os.environ.items() if key != "P4PASSWD" }

# Returns the password for --p4-admin-user. We prompt for it rather than accepting it as an arg, so it doesn't appear in
# the shell history, and we prompt at the start of each script, so a long-running script doesn't stop to wait for input
# near the end. If P4PASSWD is set, we use it instead of prompting.
def get_local_p4_password(args):
    if "P4PASSWD" in os.environ:
        spear.log("Using P4PASSWD as the Perforce password.")
        return os.environ["P4PASSWD"]
    else:
        return getpass.getpass(f"Perforce password for {args.p4_admin_user}: ")

# Returns the P4PORT for connecting to the Perforce server from this machine: --p4-port if it is specified, or the
# server's port setting with the instance's public IP address as the host.
def get_local_p4_port(args, p4d_server, public_ip_address):
    spear.log("Getting P4PORT...")

    if args.p4_port is not None:
        spear.log("Using --p4-port: ", args.p4_port)
        p4_port = args.p4_port
    else:
        p4_port = _get_p4_port(p4d_server=p4d_server, host=public_ip_address)
        spear.log("P4PORT: ", p4_port)

    spear.log("Finished getting P4PORT.")

    return p4_port

def get_local_public_ip_address():
    url = "https://checkip.amazonaws.com"
    spear.log("Reading this machine's public IP address from: ", url)
    with urllib.request.urlopen(url, timeout=10) as response:
        local_public_ip_address = ipaddress.ip_address(response.read().decode().strip())
    spear.log("This machine's public IP address: ", local_public_ip_address)
    return local_public_ip_address

# We don't want to mix the output from different runs, so we delete the output dir for this instance if it exists.
# We save the args in saved_arg_names[server_type] to args.json, a new update ID and the AWS descriptions of the
# instance, its elastic IP (if it has one), and its volumes to aws_instance.json, the instance's block devices and
# /etc/fstab to lsblk.json and fstab, the SSH user's ~/.spconfig to spconfig, and /etc/iptables/rules.v4 and rules.v6
# (if they exist) to the iptables dir.
def write_local_output_files(args, aws_instance_desc, server_type):
    assert server_type in _server_types
    spear.log("Writing local output files...")

    local_output_dir = get_local_output_dir(args=args)
    if os.path.exists(local_output_dir):
        spear.log("Removing existing output dir: ", local_output_dir)
        shutil.rmtree(local_output_dir)

    spear.log("Creating output dir: ", local_output_dir)
    os.makedirs(local_output_dir)

    # We save the args, so the run_server_<server-type>_update.py scripts don't need them again. saved_arg_names must
    # not include --local-output-dir, which those scripts need to find args.json.
    saved_arg_names = {
        "default": ["aws_ami_id", "aws_instance_name", "aws_profile", "aws_region", "ssh_key", "ssh_port", "ssh_user"],
        "perforce": ["aws_ami_id", "aws_instance_name", "aws_profile", "aws_region", "p4_admin_user", "p4_bin", "p4_port", "ssh_key", "ssh_port", "ssh_user"]}
    args_file = spear.path.realpath(local_output_dir, "args.json")
    spear.log("Writing file: ", args_file)
    with open(args_file, "w") as f:
        json.dump({ arg_name: getattr(args, arg_name) for arg_name in saved_arg_names[server_type] }, f, indent=4)

    # Every run of a run_server_*_pre_update.py script saves a new update ID, which the
    # run_server_<server-type>_update.py scripts include in the new instance's client token and in the snapshot
    # descriptions, so they can't be confused with the new instance and snapshots of a different update.
    update_id = datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    spear.log("Update ID: ", update_id)

    volumes = aws_instance_desc["volumes"]
    remote_volumes = aws_instance_desc["remote_volumes"]

    aws_instance_file = spear.path.realpath(local_output_dir, "aws_instance.json")
    spear.log("Writing file: ", aws_instance_file)
    with open(aws_instance_file, "w") as f:
        json.dump({
            "update_id": update_id,
            "aws_instance": aws_instance_desc["aws_instance"],
            "aws_instance_attributes": aws_instance_desc["aws_instance_attributes"],
            "elastic_ip": aws_instance_desc["elastic_ip"],
            "data_volume_ids": volumes["data_volume_ids"],
            "other_volume_ids": volumes["other_volume_ids"],
            "volumes": volumes["volumes"],
            "snapshots": volumes["snapshots"]}, f, indent=4, default=str)

    lsblk_file = spear.path.realpath(local_output_dir, "lsblk.json")
    spear.log("Writing file: ", lsblk_file)
    with open(lsblk_file, "w") as f:
        f.write(remote_volumes["lsblk"])

    fstab_file = spear.path.realpath(local_output_dir, "fstab")
    spear.log("Writing file: ", fstab_file)
    with open(fstab_file, "w") as f:
        f.write(remote_volumes["fstab"])

    spconfig_file = spear.path.realpath(local_output_dir, "spconfig")
    spear.log("Writing file: ", spconfig_file)
    with open(spconfig_file, "w") as f:
        f.write(aws_instance_desc["spconfig"])

    # We always create the iptables dir, even if it is empty, so run_server_<server-type>_update.py can tell that this
    # output includes the firewall rules.
    iptables_dir = spear.path.realpath(local_output_dir, "iptables")
    spear.log("Creating output dir: ", iptables_dir)
    os.makedirs(iptables_dir)
    for file_name, rules in aws_instance_desc["firewall"].items():
        rules_file = spear.path.realpath(iptables_dir, file_name)
        spear.log("Writing file: ", rules_file)
        with open(rules_file, "w") as f:
            f.write(rules)

    spear.log("Finished writing local output files.")

# We read the files that write_local_output_files(...) saved, and return the contents of aws_instance.json along with
# the saved args, block devices, /etc/fstab, ~/.spconfig, and firewall rules.
def read_local_output_files(args, server_type):
    assert server_type in _server_types

    local_output_dir = get_local_output_dir(args=args)
    spear.log(f"Reading files saved by run_server_{server_type}_pre_update.py from: ", local_output_dir)

    # If args.json, the iptables dir, or the update ID is missing, the files were saved by an older version of
    # run_server_<server-type>_pre_update.py, so run it again.
    assert os.path.isdir(local_output_dir)
    args_file = spear.path.realpath(local_output_dir, "args.json")
    assert os.path.isfile(args_file)
    iptables_dir = spear.path.realpath(local_output_dir, "iptables")
    assert os.path.isdir(iptables_dir)
    with open(spear.path.realpath(local_output_dir, "aws_instance.json")) as f:
        saved = json.load(f)
    assert "update_id" in saved

    with open(args_file) as f:
        saved["args"] = json.load(f)
    with open(spear.path.realpath(local_output_dir, "lsblk.json")) as f:
        saved["lsblk"] = f.read()
    with open(spear.path.realpath(local_output_dir, "fstab")) as f:
        saved["fstab"] = f.read()
    with open(spear.path.realpath(local_output_dir, "spconfig")) as f:
        saved["spconfig"] = f.read()

    # If this fails, the files were saved for a different server type, so run the scripts for that server type
    # instead.
    saved_server_type = get_remote_spconfig(spconfig_str=saved["spconfig"]).SP_CONFIG.SERVER_TYPE
    spear.log("Saved server type: ", saved_server_type)
    assert saved_server_type == server_type

    saved["firewall"] = {}
    for file_name in sorted(os.listdir(iptables_dir)):
        assert file_name in ["rules.v4", "rules.v6"]
        with open(spear.path.realpath(iptables_dir, file_name)) as f:
            saved["firewall"][file_name] = f.read()

    # If this fails, the files were saved for a different instance.
    assert saved["args"]["aws_instance_name"] == args.aws_instance_name
    assert get_aws_tag(resource=saved["aws_instance"], key="Name") == args.aws_instance_name

    # We set the remaining args to the values that run_server_<server-type>_pre_update.py saved, so they don't
    # need to be specified again.
    args.aws_ami_id = saved["args"]["aws_ami_id"]
    args.aws_profile = saved["args"]["aws_profile"]
    args.aws_region = saved["args"]["aws_region"]
    args.ssh_key = saved["args"]["ssh_key"]
    args.ssh_port = saved["args"]["ssh_port"]
    args.ssh_user = saved["args"]["ssh_user"]
    if server_type == "perforce":
        args.p4_admin_user = saved["args"]["p4_admin_user"]
        args.p4_bin = saved["args"]["p4_bin"]
        args.p4_port = saved["args"]["p4_port"]

    spear.log("Saved args:")
    log_dict(d=saved["args"])
    spear.log("Saved instance:")
    log_dict(d={
        "InstanceId": saved["aws_instance"]["InstanceId"],
        "InstanceType": saved["aws_instance"]["InstanceType"],
        "ImageId": saved["aws_instance"]["ImageId"],
        "LaunchTime": saved["aws_instance"]["LaunchTime"],
        "ElasticIp": (saved["elastic_ip"] or {}).get("PublicIp"),
        "DataVolumeIds": saved["data_volume_ids"],
        "OtherVolumeIds": saved["other_volume_ids"],
        "Firewall": list(saved["firewall"].keys())})
    spear.log("Saved update ID: ", saved["update_id"])

    return saved

# We save a copy of each Perforce config file that lives outside the data volumes to the perforce dir, mirroring each
# file's absolute path, e.g., /etc/perforce/p4dctl.conf is saved to perforce/etc/perforce/p4dctl.conf. We save a
# description of the Perforce server (including the mode and owner of each saved file and dir) to perforce.json.
def write_local_perforce_output_files(args, p4d_server, perforce_remote, perforce_dirs, p4_port):
    spear.log("Writing local Perforce output files...")

    local_perforce_output_dir = _get_local_perforce_output_dir(args=args)
    spear.log("Creating output dir: ", local_perforce_output_dir)
    os.makedirs(local_perforce_output_dir)

    for path, backup_file in perforce_remote["backup_files"].items():
        local_file = _get_local_perforce_backup_file(args=args, path=path)
        spear.log("Writing file: ", local_file)
        os.makedirs(os.path.dirname(local_file), exist_ok=True)
        with open(local_file, "wb") as f:
            f.write(backup_file["contents"])

    perforce_file = spear.path.realpath(get_local_output_dir(args=args), "perforce.json")
    spear.log("Writing file: ", perforce_file)
    with open(perforce_file, "w") as f:
        json.dump({
            "p4d_server": p4d_server,
            "p4d_version": perforce_remote["p4d_version"],
            "p4_port": p4_port,
            "perforce_uid": perforce_remote["perforce_uid"],
            "perforce_gid": perforce_remote["perforce_gid"],
            "dirs": perforce_dirs,
            "backup_files": { path: { k: v for k, v in backup_file.items() if k != "contents" } for path, backup_file in perforce_remote["backup_files"].items() }}, f, indent=4)

    spear.log("Finished writing local Perforce output files.")

# We read the files that write_local_perforce_output_files(...) saved, and return the contents of perforce.json along
# with the contents of each saved file.
def read_local_perforce_output_files(args):
    spear.log("Reading local Perforce output files...")

    perforce_file = spear.path.realpath(get_local_output_dir(args=args), "perforce.json")
    spear.log("Reading file: ", perforce_file)
    with open(perforce_file) as f:
        perforce = json.load(f)

    for path, backup_file in perforce["backup_files"].items():
        local_file = _get_local_perforce_backup_file(args=args, path=path)
        spear.log("Reading file: ", local_file)
        with open(local_file, "rb") as f:
            backup_file["contents"] = f.read()
        assert len(backup_file["contents"]) == backup_file["size"]

    spear.log("Saved Perforce server:")
    log_dict(d={
        "Name": perforce["p4d_server"]["name"],
        "Port": perforce["p4d_server"]["port"],
        "Root": perforce["p4d_server"]["root"],
        "P4PORT": perforce["p4_port"],
        "p4dVersion": perforce["p4d_version"],
        "PerforceUidGid": f"{perforce['perforce_uid']}/{perforce['perforce_gid']}"})
    spear.log("Saved Perforce files:")
    log_table(rows=[ {"Path": path, "Mode": f["mode"], "Owner": f["owner"], "Group": f["group"], "Size": f["size"]} for path, f in perforce["backup_files"].items() ])

    spear.log("Finished reading local Perforce output files.")

    return perforce

# If p4_port's fingerprint is already trusted, then this succeeds without changing anything. After a server update, this
# is the case if the old instance has an elastic IP, because the new instance uses the same SSL certificate (which lives
# on a data volume). We don't force p4 to trust a different fingerprint, because that would indicate a problem.
def trust_local_perforce_server(p4_bin, p4_port):
    spear.log(f"Trusting Perforce server at {p4_port} from this machine...")
    run_local_cmd(executable=p4_bin, cmd_args={"-p": p4_port, "trust": None, "-y": None})
    spear.log(f"Finished trusting Perforce server at {p4_port} from this machine.")

# cmd_args is a dict that maps each argument to its value, e.g., {"-p": 22, "-o": ["BatchMode=yes", "LogLevel=ERROR"]}.
# A key with a None or "" value is passed by itself, a key with a list value is repeated once per item (with each item
# treated the same way as a single value), and a key with any other value is followed by that value.
def run_local_cmd(executable, cmd_args, check=True, **kwargs):
    cmd_lines = _get_cmd_lines(cmd_args=cmd_args)
    spear.log("Executing:")
    spear.log_no_prefix("    ", shlex.quote(executable))
    for cmd_line in cmd_lines:
        spear.log_no_prefix("        ", shlex.join(cmd_line))
    return subprocess.run([executable] + [ arg for cmd_line in cmd_lines for arg in cmd_line ], check=check, **kwargs)


#
# Remote (via SSH to the instance, not via the AWS API). Every remote command assumes that the instance runs Linux,
# so we use posixpath for remote paths, because os.path and spear.path are for paths on this machine.
#

def check_remote_system(args, aws_instance):
    spear.log(f"Checking remote system {args.ssh_user}@{args.ssh_host}...")

    _check_remote_ssh_connection(args=args)

    remote_instance_id = run_remote_cmd(args=args, remote_cmd="cat /var/lib/cloud/data/instance-id", stdout=subprocess.PIPE, text=True).stdout.strip()
    spear.log("Remote instance ID: ", remote_instance_id)
    assert remote_instance_id == aws_instance["InstanceId"]

    run_remote_cmd(args=args, remote_cmd="hostname; uname -a; uptime")
    spear.log("Remote OS: ", get_remote_os_name(args=args))

    spear.log(f"Finished checking remote system {args.ssh_user}@{args.ssh_host}.")

def check_remote_volumes(args, data_volume_ids):
    spear.log("Checking that data volumes are listed in /etc/fstab by a stable identifier...")

    lsblk_str = run_remote_cmd(args=args, remote_cmd="lsblk -J -o NAME,PATH,SERIAL,SIZE,TYPE,FSTYPE,UUID,LABEL,PARTUUID,MOUNTPOINTS", stdout=subprocess.PIPE, text=True).stdout
    fstab_str = run_remote_cmd(args=args, remote_cmd="sudo -n cat /etc/fstab", stdout=subprocess.PIPE, text=True).stdout

    block_devices = json.loads(lsblk_str)["blockdevices"]
    all_block_devices = block_devices + [ child for block_device in block_devices for child in block_device.get("children", []) ]
    block_devices_by_serial = get_block_devices_by_serial(lsblk_str=lsblk_str)
    filesystem_devices = get_filesystem_devices(lsblk_str=lsblk_str, volume_ids=data_volume_ids)
    fstab_entries = get_fstab_entries(fstab_str=fstab_str)

    all_mount_points = []
    for volume_id in data_volume_ids:
        filesystem_device = filesystem_devices[volume_id]
        mount_points = [ mount_point for mount_point in filesystem_device["mountpoints"] if mount_point is not None ]
        assert filesystem_device["fstype"] is not None
        assert len(mount_points) > 0

        # Each mount point must be listed in /etc/fstab by an identifier that moves with the volume (i.e., UUID,
        # LABEL, or PARTUUID, but not a device name like /dev/nvme1n1p1, which can change on the new instance), and
        # the identifier must be unique across all block devices on this instance.
        stable_ids = {}
        for key, value in [("UUID", filesystem_device["uuid"]), ("LABEL", filesystem_device["label"]), ("PARTUUID", filesystem_device["partuuid"])]:
            if value is not None:
                stable_ids[f"{key}={value}"] = len([ block_device for block_device in all_block_devices if block_device[key.lower()] == value ])
        for mount_point in mount_points:
            matching_fstab_entries = [ fstab_entry["fields"] for fstab_entry in fstab_entries if fstab_entry["fields"][1] == mount_point ]
            assert len(matching_fstab_entries) == 1
            fstab_entry = matching_fstab_entries[0]
            assert fstab_entry[0] in stable_ids
            assert stable_ids[fstab_entry[0]] == 1
            if "nofail" not in fstab_entry[3].split(","):
                spear.log(
                    f"Note: /etc/fstab entry for {mount_point} on volume {volume_id} doesn't use 'nofail', ",
                    "so the instance won't boot if this volume is missing.")

        all_mount_points.extend(mount_points)

    run_remote_cmd(args=args, remote_cmd="sudo -n df -h " + shlex.join(all_mount_points))
    run_remote_cmd(args=args, remote_cmd="lsblk -o NAME,SERIAL,SIZE,FSTYPE,UUID,MOUNTPOINTS")

    spear.log("Finished checking that data volumes are listed in /etc/fstab by a stable identifier.")

    return {"lsblk": lsblk_str, "fstab": fstab_str, "block_devices_by_serial": block_devices_by_serial, "data_mount_points": all_mount_points}

def check_remote_spconfig(args, data_mount_points, server_type):
    spear.log("Checking ~/.spconfig...")

    # ~/.spconfig is required on every instance, because it declares the instance's server type, and each script
    # only handles one server type, so we can't accidentally run the wrong script. See get_remote_spconfig(...) for the
    # format.
    remote_home_dir = run_remote_cmd(args=args, remote_cmd="echo \"$HOME\"", stdout=subprocess.PIPE, text=True).stdout.strip()
    assert posixpath.isabs(remote_home_dir)
    spconfig_file = posixpath.join(remote_home_dir, ".spconfig")

    returncode = run_remote_cmd(args=args, remote_cmd="test -e " + shlex.quote(spconfig_file), check=False).returncode
    assert returncode in [0, 1]
    if returncode == 1:
        spear.log(f"{spconfig_file} doesn't exist on the instance. Create it and try again. See spear.server.get_remote_spconfig(...) for the format.")
    assert returncode == 0

    run_remote_cmd(args=args, remote_cmd="test -f " + shlex.quote(spconfig_file) + " && test ! -L " + shlex.quote(spconfig_file))
    spconfig_str = run_remote_cmd(args=args, remote_cmd="cat " + shlex.quote(spconfig_file), stdout=subprocess.PIPE, text=True).stdout
    spconfig = get_remote_spconfig(spconfig_str=spconfig_str)
    spear.log("Server type: ", spconfig.SP_CONFIG.SERVER_TYPE)
    assert spconfig.SP_CONFIG.SERVER_TYPE == server_type

    assert all([ posixpath.isabs(mount_point) and mount_point != posixpath.sep and posixpath.normpath(mount_point) == mount_point for mount_point in data_mount_points ])

    # Each VIRTUAL_PATH must currently be a symlink whose (unresolved) value is exactly PHYSICAL_PATH, PHYSICAL_PATH
    # must exist and resolve to a path on a data volume, and VIRTUAL_PATH's parent dir must resolve to a path that is
    # NOT on a data volume, because otherwise VIRTUAL_PATH would be moved along with the data volume and wouldn't need
    # to be recreated.
    for symlink in spconfig.SP_CONFIG.SYMLINKS:
        remote_cmd = \
            "test -L " + shlex.quote(symlink["VIRTUAL_PATH"]) + " && " + \
            "readlink -- " + shlex.quote(symlink["VIRTUAL_PATH"]) + " && " + \
            "realpath -e -- " + shlex.quote(symlink["PHYSICAL_PATH"]) + " && " + \
            "realpath -e -- " + shlex.quote(posixpath.dirname(symlink["VIRTUAL_PATH"]))
        lines = run_remote_cmd(args=args, remote_cmd=remote_cmd, stdout=subprocess.PIPE, text=True).stdout.splitlines()
        assert len(lines) == 3
        symlink_value, physical_real_path, virtual_parent_real_path = lines
        assert symlink_value == symlink["PHYSICAL_PATH"]
        assert _is_remote_path_under_any_dir(path=physical_real_path, dirs=data_mount_points)
        assert not _is_remote_path_under_any_dir(path=virtual_parent_real_path, dirs=data_mount_points)

    spear.log(f"Found {len(spconfig.SP_CONFIG.SYMLINKS)} symlinks in {spconfig_file}:")
    if len(spconfig.SP_CONFIG.SYMLINKS) == 0:
        spear.log_no_prefix("    None")
    else:
        log_table(rows=spconfig.SP_CONFIG.SYMLINKS)

    spear.log("Finished checking ~/.spconfig.")

    return spconfig_str

# We save /etc/iptables/rules.v4 and rules.v6 so they can be restored on the new instance, and we require that each
# file matches the live rules, because otherwise we wouldn't know which of the two to restore. Returns a dict that maps
# each file name to its contents, which is empty if /etc/iptables doesn't exist.
def check_remote_firewall(args):
    spear.log("Checking firewall rules in /etc/iptables...")

    returncode = run_remote_cmd(args=args, remote_cmd="test -e /etc/iptables", check=False).returncode
    assert returncode in [0, 1]
    firewall = {}
    if returncode == 0:
        run_remote_cmd(args=args, remote_cmd="test -d /etc/iptables && test ! -L /etc/iptables")
        for file_name, save_cmd in [("rules.v4", "iptables-save"), ("rules.v6", "ip6tables-save")]:
            rules_file = posixpath.join("/etc/iptables", file_name)
            returncode = run_remote_cmd(args=args, remote_cmd="sudo -n test -e " + rules_file, check=False).returncode
            assert returncode in [0, 1]
            if returncode == 1:
                spear.log(f"{rules_file} doesn't exist.")
                continue
            run_remote_cmd(args=args, remote_cmd="sudo -n test -f " + rules_file + " && sudo -n test ! -L " + rules_file)
            rules_str = run_remote_cmd(args=args, remote_cmd="sudo -n cat " + rules_file, stdout=subprocess.PIPE, text=True).stdout
            live_rules_str = run_remote_cmd(args=args, remote_cmd="sudo -n " + save_cmd, stdout=subprocess.PIPE, text=True).stdout
            assert get_firewall_rules(rules_str=rules_str) == get_firewall_rules(rules_str=live_rules_str)
            spear.log(f"{rules_file} matches the live rules:")
            for line in get_firewall_rules(rules_str=rules_str):
                spear.log_no_prefix("    ", line)
            firewall[file_name] = rules_str
    else:
        spear.log("/etc/iptables doesn't exist, so no firewall rules will be restored on the new instance.")

    spear.log("Finished checking firewall rules in /etc/iptables.")

    return firewall

def check_remote_perforce_dirs(args, p4d_server, data_mount_points):
    spear.log(f"Checking remote Perforce dirs for server '{p4d_server['name']}'...")

    server_dir = posixpath.dirname(p4d_server["root"])

    spear.log("Data mount points: ", data_mount_points)
    for subdir in _perforce_server_subdirs:
        assert posixpath.join(server_dir, subdir) in data_mount_points

    for path in [ posixpath.join(server_dir, path) for path in _perforce_server_files ]:
        spear.log("Checking file: ", path)
        run_remote_cmd(args=args, remote_cmd=f"sudo -n test -f {shlex.quote(path)}")

    ssl_paths = [ posixpath.join(server_dir, path) for path in [_perforce_server_ssl_dir] + _perforce_server_ssl_files ]
    ssl_stats = { path: get_remote_stat(args=args, path=path) for path in ssl_paths }
    spear.log("SSL dir and files:")
    log_table(rows=[ {"Path": path, "Type": s["type"], "Mode": s["mode"], "Owner": s["owner"], "Group": s["group"]} for path, s in ssl_stats.items() ])
    assert ssl_stats[ssl_paths[0]]["type"] == "directory"
    assert all([ ssl_stats[path]["type"] == "regular file" for path in ssl_paths[1:] ])
    assert all([ s["owner"] == "perforce" for s in ssl_stats.values() ])

    # These dirs live outside the data volumes, so we save their modes and owners and restore them on the new instance.
    dirs = {}
    for path in [_perforce_dir, posixpath.join(_perforce_dir, "bin"), posixpath.join(_perforce_dir, "sbin"), posixpath.dirname(server_dir), server_dir]:
        path_stat = get_remote_stat(args=args, path=path)
        assert path_stat["type"] == "directory"
        dirs[path] = {"mode": path_stat["mode"], "owner": path_stat["owner"], "group": path_stat["group"]}
    spear.log("Perforce dirs outside the data volumes:")
    log_table(rows=[ {"Path": path, "Mode": d["mode"], "Owner": d["owner"], "Group": d["group"]} for path, d in dirs.items() ])

    spear.log(f"Finished checking remote Perforce dirs for server '{p4d_server['name']}'.")

    return dirs

# Returns the new p4d version. We check that p4dctl's nightly maintenance applies to the Perforce server, and that the
# p4-server package didn't set up a default Perforce server of its own.
def check_remote_new_perforce_server(args, p4d_server):
    spear.log(f"Checking Perforce server '{p4d_server['name']}' on new instance...")

    p4d_version = run_remote_cmd(args=args, remote_cmd="p4d -V", stdout=subprocess.PIPE, text=True).stdout
    rev_lines = [ line for line in p4d_version.splitlines() if line.startswith("Rev. ") ]
    assert len(rev_lines) == 1
    spear.log("p4d version: ", rev_lines[0])

    p4_port = shlex.quote(get_remote_p4_port(p4d_server=p4d_server))
    run_remote_cmd(args=args, remote_cmd=f"p4 -p {p4_port} trust -y")
    run_remote_cmd(args=args, remote_cmd=f"p4 -p {p4_port} info")

    p4dctl_list = run_remote_cmd(args=args, remote_cmd="sudo -n p4dctl list -t p4d -EMAINTENANCE=true", stdout=subprocess.PIPE, text=True).stdout
    lines = p4dctl_list.strip().splitlines()
    spear.log("Perforce servers with MAINTENANCE=true: ", lines)
    assert len(lines) == 1
    assert lines[0].split()[2] == p4d_server["name"]

    default_server_dir = shlex.quote(f"/var/lib/perforce/p4-{p4d_server['name']}")
    run_remote_cmd(args=args, remote_cmd=f"test ! -e {default_server_dir}")

    spear.log(f"Finished checking Perforce server '{p4d_server['name']}' on new instance.")

    return rev_lines[0]

def get_remote_os_name(args):
    return run_remote_cmd(args=args, remote_cmd=". /etc/os-release && echo \"$PRETTY_NAME\"", stdout=subprocess.PIPE, text=True).stdout.strip()

# Returns a dict that maps the ID of each volume that the instance was launched with from the AMI to its shortest mount
# point (e.g., / rather than /boot or /boot/efi, and /tmp rather than /var/tmp), or to None if it isn't mounted.
def get_remote_os_volume_mount_points(args, image, aws_instance):
    spear.log("Getting mount points of volumes provided by the AMI...")

    lsblk_str = run_remote_cmd(args=args, remote_cmd="lsblk -J -o NAME,PATH,SERIAL,TYPE,MOUNTPOINTS", stdout=subprocess.PIPE, text=True).stdout
    block_devices_by_serial = get_block_devices_by_serial(lsblk_str=lsblk_str)

    image_device_names = [ mapping["DeviceName"] for mapping in image["BlockDeviceMappings"] ]
    mappings = [ mapping for mapping in aws_instance["BlockDeviceMappings"] if mapping["DeviceName"] in image_device_names ]
    assert image["RootDeviceName"] in [ mapping["DeviceName"] for mapping in mappings ]

    os_volume_mount_points = {}
    for mapping in mappings:
        volume_id = mapping["Ebs"]["VolumeId"]
        assert volume_id.replace("-", "") in block_devices_by_serial
        disk = block_devices_by_serial[volume_id.replace("-", "")]
        mount_points = [ mount_point for block_device in [disk] + disk.get("children", []) for mount_point in block_device["mountpoints"] if mount_point is not None ]
        if len(mount_points) == 0:
            os_volume_mount_points[volume_id] = None
        else:
            os_volume_mount_points[volume_id] = min(mount_points, key=lambda mount_point: (len(mount_point), mount_point))
        spear.log(f"Volume {volume_id} ({mapping['DeviceName']}, {disk['path']}): ", os_volume_mount_points[volume_id])
        if mapping["DeviceName"] == image["RootDeviceName"]:
            assert os_volume_mount_points[volume_id] == "/"

    spear.log("Finished getting mount points of volumes provided by the AMI.")

    return os_volume_mount_points

# Returns a dict in the same format as read_local_output_files(...), which describes how update_remote_new_instance(...)
# should set up a new instance created by a tools/run_server_<server-type>_create.py script, i.e., the mount point of
# each data volume (in lsblk.json and /etc/fstab), the firewall rules, and ~/.spconfig. data_volumes is a list of dicts
# in the same order as data_volume_ids (see update_aws_data_volumes(...)). If the AMI provides /etc/iptables/rules.v4,
# we open each of firewall_ports right after the SSH port.
def get_remote_new_server_saved(args, data_volumes, data_volume_ids, spconfig_str, fstab_options, firewall_ports):
    spear.log("Getting remote instance setup...")

    lsblk_str = run_remote_cmd(args=args, remote_cmd="lsblk -J -o NAME,PATH,SERIAL,SIZE,TYPE,FSTYPE,UUID,LABEL,PARTUUID,MOUNTPOINTS", stdout=subprocess.PIPE, text=True).stdout
    lsblk = json.loads(lsblk_str)
    block_devices_by_serial = { block_device["serial"]: block_device for block_device in lsblk["blockdevices"] if block_device["serial"] is not None }

    fstab_lines = []
    assert len(data_volumes) == len(data_volume_ids)
    for data_volume, volume_id in zip(data_volumes, data_volume_ids):
        disk = block_devices_by_serial[volume_id.replace("-", "")]
        assert disk["fstype"] == "ext4"
        assert disk["uuid"] is not None
        disk["mountpoints"] = [data_volume["mount_point"]]
        fstab_lines.append(f"UUID={disk['uuid']}  {data_volume['mount_point']}  ext4  {fstab_options}  0  2")
    fstab_str = "\n".join(fstab_lines) + "\n"

    firewall = {}
    returncode = run_remote_cmd(args=args, remote_cmd="test -e /etc/iptables/rules.v4", check=False).returncode
    assert returncode in [0, 1]
    if returncode == 0:
        rules_str = run_remote_cmd(args=args, remote_cmd="sudo -n cat /etc/iptables/rules.v4", stdout=subprocess.PIPE, text=True).stdout
        rules = get_firewall_rules(rules_str=rules_str)
        ssh_rule = f"-A INPUT -p tcp -m tcp --dport {args.ssh_port} -m state --state NEW -j ACCEPT"
        new_rules = [ f"-A INPUT -p tcp -m tcp --dport {port} -m state --state NEW -j ACCEPT" for port in firewall_ports ]
        new_rules = [ new_rule for new_rule in new_rules if new_rule not in rules ]
        if len(new_rules) > 0:
            lines = rules_str.splitlines()
            ssh_rule_indices = [ i for i, line in enumerate(lines) if line == ssh_rule ]
            if len(ssh_rule_indices) != 1:
                spear.log(
                    f"Expected exactly one '{ssh_rule}' rule in /etc/iptables/rules.v4, so we know where to add the rules for ports {firewall_ports}. ",
                    f"Add {new_rules} to /etc/iptables/rules.v4 yourself, and try again.")
            assert len(ssh_rule_indices) == 1
            lines[ssh_rule_indices[0] + 1:ssh_rule_indices[0] + 1] = new_rules
            rules_str = "\n".join(lines) + "\n"
        firewall["rules.v4"] = rules_str
    else:
        spear.log("/etc/iptables/rules.v4 doesn't exist, so we don't add any firewall rules.")

    spear.log("Finished getting remote instance setup.")

    return {"lsblk": json.dumps(lsblk), "fstab": fstab_str, "firewall": firewall, "spconfig": spconfig_str, "data_volume_ids": data_volume_ids}

# ~/.spconfig is a YAML file that follows the same conventions as SPEAR's config files, e.g.:
#
#     SP_CONFIG:
#       SERVER_TYPE: "default" # IMPORTANT: must be set to "default" or "perforce" (affects server update logic)
#       SYMLINKS:
#         - PHYSICAL_PATH: "/data/home/ubuntu/code"
#           VIRTUAL_PATH: "/home/ubuntu/code"
#         - PHYSICAL_PATH: "/data/home/ubuntu/.bashrc"
#           VIRTUAL_PATH: "/home/ubuntu/.bashrc"
#
# SERVER_TYPE is required, and must be one of _server_types. SYMLINKS is optional, and lists files and dirs in the SSH
# user's home dir (or anywhere else on a volume that is NOT moved, e.g., the root volume) that have been moved to a data
# volume and replaced with a symlink. PHYSICAL_PATH is the file or dir's path on the data volume, and VIRTUAL_PATH is
# the path of the symlink that points to it. After the server update, each VIRTUAL_PATH is recreated as a symlink to
# PHYSICAL_PATH. We list PHYSICAL_PATH first, because ln -s takes its arguments in the same order. Both paths must be
# absolute. yacs rejects unknown keys and values whose type doesn't match the default value's type, and we reject
# non-string paths, so a typo or a value that YAML interprets as something other than a string (e.g., an unquoted no)
# fails instead of being ignored. Returns a frozen yacs.config.CfgNode.
def get_remote_spconfig(spconfig_str):
    spconfig = yacs.config.CfgNode(init_dict={"SP_CONFIG": {"SERVER_TYPE": "", "SYMLINKS": []}})
    spconfig.merge_from_other_cfg(yacs.config.CfgNode.load_cfg(spconfig_str))
    spconfig.freeze()

    assert spconfig.SP_CONFIG.SERVER_TYPE in _server_types
    assert isinstance(spconfig.SP_CONFIG.SYMLINKS, list)
    for symlink in spconfig.SP_CONFIG.SYMLINKS:
        assert isinstance(symlink, dict)
        assert set(symlink.keys()) == {"PHYSICAL_PATH", "VIRTUAL_PATH"}
        for path in [symlink["PHYSICAL_PATH"], symlink["VIRTUAL_PATH"]]:
            assert isinstance(path, str)
            assert posixpath.isabs(path)
            assert posixpath.normpath(path) == path

    assert len(set([ symlink["VIRTUAL_PATH"] for symlink in spconfig.SP_CONFIG.SYMLINKS ])) == len(spconfig.SP_CONFIG.SYMLINKS)
    assert len(set([ symlink["PHYSICAL_PATH"] for symlink in spconfig.SP_CONFIG.SYMLINKS ])) == len(spconfig.SP_CONFIG.SYMLINKS)

    return spconfig

# Returns the type (e.g., "regular file" or "directory"), octal mode, owner, and group of a remote path.
def get_remote_stat(args, path):
    stat_fields = run_remote_cmd(args=args, remote_cmd=f"sudo -n stat -c '%F|%a|%U|%G' {shlex.quote(path)}", stdout=subprocess.PIPE, text=True).stdout.strip().split("|")
    assert len(stat_fields) == 4
    return {"type": stat_fields[0], "mode": stat_fields[1], "owner": stat_fields[2], "group": stat_fields[3]}

def get_remote_p4d_server(args):
    spear.log("Getting remote Perforce server...")

    # We expect exactly one p4d server. p4dctl prints a header line (Type, Owner, Name, Config) to stderr, and one
    # line per server to stdout, e.g.:
    #
    #     p4d      perforce     master       port=ssl:5432 root=/opt/perforce/servers/master/root
    #
    p4dctl_list = run_remote_cmd(args=args, remote_cmd="sudo -n p4dctl list -t p4d", stdout=subprocess.PIPE, text=True).stdout
    lines = p4dctl_list.strip().splitlines()
    assert len(lines) == 1
    fields = lines[0].split()
    assert fields[0] == "p4d"

    config = {}
    for field in fields[3:]:
        key, value = field.split("=", 1)
        assert key not in config
        config[key] = value

    p4d_server = {"name": fields[2], "port": config["port"], "root": config["root"]}
    spear.log("Perforce server:")
    log_dict(d=p4d_server)

    # We assume the standard layout, where P4ROOT is <server dir>/root and the journals are in <server dir>/journals.
    assert posixpath.isabs(p4d_server["root"])
    assert posixpath.basename(p4d_server["root"]) == "root"

    spear.log("Finished getting remote Perforce server.")

    return p4d_server

# Returns the P4PORT for connecting to the Perforce server from the instance itself.
def get_remote_p4_port(p4d_server):
    return _get_p4_port(p4d_server=p4d_server, host="localhost")

# p4dctl prints its status to stderr, e.g., "'master' p4d service is running.". We require that the status is either
# running or not running, and we stop if it is anything else.
def is_remote_perforce_server_running(args, p4d_server):
    result = run_remote_cmd(args=args, remote_cmd=f"sudo -n p4dctl status {shlex.quote(p4d_server['name'])}", check=False, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    status = result.stdout.strip()
    spear.log("p4dctl status: ", status)
    if status == f"'{p4d_server['name']}' p4d service is running.":
        assert result.returncode == 0
        return True
    else:
        assert "not running" in status
        return False

# The new instance has a new host key, and ~/.ssh/known_hosts might have a different key for the same address (e.g.,
# the old instance's key, because the elastic IP moved). So we remove any key for that address, and then we accept and
# record the new instance's key the first time we connect. Every later SSH command requires that key.
def wait_for_remote_ssh(args):
    spear.log(f"Removing any old host key for {args.ssh_host} from ~/.ssh/known_hosts...")
    if args.ssh_port == 22:
        known_hosts_name = args.ssh_host
    else:
        known_hosts_name = f"[{args.ssh_host}]:{args.ssh_port}"
    run_local_cmd(executable="ssh-keygen", cmd_args={"-R": known_hosts_name})
    spear.log(f"Finished removing any old host key for {args.ssh_host} from ~/.ssh/known_hosts.")

    spear.log(f"Waiting for SSH connection to {args.ssh_user}@{args.ssh_host} (up to {_ssh_attempts} attempts, {_ssh_attempt_delay_seconds} seconds apart)...")
    connected = False
    for attempt in range(_ssh_attempts):
        result = run_remote_cmd(args=args, remote_cmd="true", check=False, strict_host_key_checking="accept-new", stderr=subprocess.PIPE, text=True)
        if result.returncode == 0:
            connected = True
            break
        spear.log("SSH failed: ", result.stderr.strip())
        time.sleep(_ssh_attempt_delay_seconds)
    if not connected:
        spear.log(
            f"Timed out waiting for SSH connection to {args.ssh_user}@{args.ssh_host}. ",
            "Check the SSH errors above (e.g., if SSH is restricted to a VPN, connect to it), and try again.")
        assert False
    spear.log(f"Finished waiting for SSH connection to {args.ssh_user}@{args.ssh_host}.")

# cloud-init runs apt on first boot, so we wait for it to finish before we install anything. cloud-init status returns
# 2 if cloud-init finished with recoverable errors.
def wait_for_remote_cloud_init(args):
    spear.log("Waiting for cloud-init to finish...")
    returncode = run_remote_cmd(args=args, remote_cmd="cloud-init status --wait", check=False).returncode
    assert returncode in [0, 2]
    spear.log("Finished waiting for cloud-init to finish.")

# We only format a data volume if neither lsblk nor blkid finds a filesystem or a partition table on it, so we never
# format a volume that has data on it.
def update_remote_data_volume_filesystems(args, data_volume_ids):
    spear.log("Formatting data volumes...")

    lsblk_str = run_remote_cmd(args=args, remote_cmd="lsblk -J -o NAME,PATH,SERIAL,SIZE,TYPE,FSTYPE", stdout=subprocess.PIPE, text=True).stdout
    block_devices_by_serial = get_block_devices_by_serial(lsblk_str=lsblk_str)

    for volume_id in data_volume_ids:
        if volume_id.replace("-", "") not in block_devices_by_serial:
            spear.log(f"Data volume {volume_id} isn't visible on the instance yet. Try again in a few minutes.")
        assert volume_id.replace("-", "") in block_devices_by_serial
        disk = block_devices_by_serial[volume_id.replace("-", "")]
        assert disk["type"] == "disk"
        assert "children" not in disk
        if disk["fstype"] is None:
            path = shlex.quote(disk["path"])
            returncode = run_remote_cmd(args=args, remote_cmd="sudo -n blkid -p " + path, check=False).returncode
            assert returncode == 2 # blkid didn't find anything
            run_remote_cmd(args=args, remote_cmd="sudo -n mkfs.ext4 -q " + path)
        else:
            spear.log(f"Data volume {volume_id} ({disk['path']}) already has a filesystem: ", disk["fstype"])
            assert disk["fstype"] == "ext4"

    run_remote_cmd(args=args, remote_cmd="sudo -n udevadm settle")

    spear.log("Finished formatting data volumes.")

def update_remote_new_instance(args, saved, new_instance, server_type):
    spear.log("Updating new instance via SSH...")

    data_mount_points = _get_data_mount_points(saved=saved)
    wait_for_remote_ssh(args=args)
    check_remote_system(args=args, aws_instance=new_instance)
    _restore_remote_fstab(args=args, saved=saved, data_mount_points=data_mount_points)
    _restore_remote_firewall(args=args, saved=saved)
    _restore_remote_spconfig(args=args, saved=saved, data_mount_points=data_mount_points, server_type=server_type)
    _grow_remote_filesystems(args=args, saved=saved, new_instance=new_instance)
    remote_volumes = check_remote_volumes(args=args, data_volume_ids=saved["data_volume_ids"])

    spear.log("Finished updating new instance via SSH.")

    return remote_volumes

# We write the key to a temporary file first, so if the download fails, running the script again downloads it again.
def install_remote_perforce_keyring(args):
    spear.log("Installing Perforce package signing key...")

    returncode = run_remote_cmd(args=args, remote_cmd="test -e " + _perforce_keyring_file, check=False).returncode
    assert returncode in [0, 1]
    if returncode == 0:
        spear.log(f"{_perforce_keyring_file} already exists.")
    else:
        new_keyring_file = _perforce_keyring_file + ".server-update-new"
        run_remote_cmd(args=args, remote_cmd=f"set -o pipefail && wget -qO- {_perforce_keyring_url} | gpg --dearmor | sudo -n tee {new_keyring_file} > /dev/null")
        run_remote_cmd(args=args, remote_cmd=f"sudo -n chmod 0644 {new_keyring_file} && sudo -n mv {new_keyring_file} {_perforce_keyring_file}")
    run_remote_cmd(args=args, remote_cmd="test -f " + _perforce_keyring_file)

    spear.log("Finished installing Perforce package signing key.")

# files maps each path to a dict with the file's contents (as bytes), mode, owner, group, and size (see
# read_local_perforce_output_files(...)). Each file must either be missing on the instance, or have the same contents,
# or we back it up before overwriting it. We update each file's mode and owner separately, in case an earlier run wrote
# the file but failed before updating them.
def update_remote_perforce_files(args, files):
    spear.log("Updating Perforce files...")

    for path, file in files.items():
        quoted_path = shlex.quote(path)
        returncode = run_remote_cmd(args=args, remote_cmd="sudo -n test -e " + quoted_path, check=False).returncode
        assert returncode in [0, 1]
        write_file = True
        if returncode == 0:
            contents = run_remote_cmd(args=args, remote_cmd="sudo -n cat " + quoted_path, stdout=subprocess.PIPE).stdout
            if contents == file["contents"]:
                spear.log(f"{path} already has the expected contents.")
                write_file = False
            else:
                backup_path = shlex.quote(path + ".bak-server-update")
                run_remote_cmd(args=args, remote_cmd=f"sudo -n test -e {backup_path} || sudo -n cp -a {quoted_path} {backup_path}")
        if write_file:
            spear.log("Writing file: ", path)
            run_remote_cmd(args=args, remote_cmd=f"sudo -n tee {quoted_path} > /dev/null", input=file["contents"])

        _update_remote_perforce_stat(args=args, path=path, expected_stat=file)
        path_stat = get_remote_stat(args=args, path=path)
        assert path_stat["type"] == "regular file"

    log_table(rows=[ {"Path": path, "Mode": f["mode"], "Owner": f["owner"], "Group": f["group"], "Size": f["size"]} for path, f in files.items() ])

    spear.log("Finished updating Perforce files.")

# We install the newest build of p4_release (e.g., "2026.1") in Perforce's apt repo, so a new instance doesn't silently
# get a different Perforce release than the one we tested. We can't install an exact build, because the repo only keeps
# the newest build of each release. If the packages are already installed, they must all have the same version, and it
# must be a build of p4_release. If hold is True, we hold the packages, so apt-get upgrade doesn't upgrade them, and
# dpkg-query reports "hold ok installed" for them from then on. If hold is False, we leave any existing holds as they
# are.
def install_remote_perforce_packages(args, p4_release, hold):
    spear.log(f"Installing Perforce packages for release {p4_release}...")

    packages = " ".join(_perforce_packages)
    dpkg_query_cmd = f"dpkg-query -W -f='${{Package}}|${{Status}}|${{Version}}\\n' {packages}"

    result = run_remote_cmd(args=args, remote_cmd=dpkg_query_cmd, check=False, stdout=subprocess.PIPE, text=True)
    if result.returncode == 0 and all([ "|install ok installed|" in line or "|hold ok installed|" in line for line in result.stdout.splitlines() ]):
        spear.log("Perforce packages are already installed.")
    else:
        run_remote_cmd(args=args, remote_cmd="sudo -n env DEBIAN_FRONTEND=noninteractive apt-get update")

        # Each line is "p4-server | <version> | <source>", and apt-cache madison lists the newest version first. We run it
        # with sudo, because perforce.list is only readable by root, and apt-cache silently ignores sources that it can't
        # read.
        madison = run_remote_cmd(args=args, remote_cmd="sudo -n apt-cache madison p4-server", stdout=subprocess.PIPE, text=True).stdout
        available_versions = [ line.split("|")[1].strip() for line in madison.splitlines() ]
        spear.log("Available p4-server versions: ", available_versions)
        release_versions = [ version for version in available_versions if version.startswith(f"{p4_release}-") ]
        assert len(release_versions) > 0

        package_versions = " ".join([ f"{package}={release_versions[0]}" for package in _perforce_packages ])
        run_remote_cmd(args=args, remote_cmd=f"sudo -n env DEBIAN_FRONTEND=noninteractive apt-get install -y {package_versions}")

    result = run_remote_cmd(args=args, remote_cmd=dpkg_query_cmd, stdout=subprocess.PIPE, text=True)
    spear.log_no_prefix(result.stdout)
    versions = { line.split("|")[0]: line.split("|")[2] for line in result.stdout.splitlines() }
    assert sorted(versions.keys()) == sorted(_perforce_packages)
    assert len(set(versions.values())) == 1
    version = versions[_perforce_packages[0]]
    assert version.startswith(f"{p4_release}-")

    if hold:
        run_remote_cmd(args=args, remote_cmd=f"sudo -n apt-mark hold {packages}")
        result = run_remote_cmd(args=args, remote_cmd=dpkg_query_cmd, stdout=subprocess.PIPE, text=True)
        assert sorted(result.stdout.splitlines()) == sorted([ f"{package}|hold ok installed|{version}" for package in _perforce_packages ])
    else:
        spear.log("Not holding Perforce packages.")

    spear.log("Finished installing Perforce packages.")

# dirs maps each path to a dict with the dir's mode, owner, and group (see check_remote_perforce_dirs(...)), and each
# dir must already exist.
def update_remote_perforce_dirs(args, dirs):
    spear.log("Updating Perforce dirs...")
    for path, expected_stat in dirs.items():
        _update_remote_perforce_stat(args=args, path=path, expected_stat=expected_stat)
        assert get_remote_stat(args=args, path=path)["type"] == "directory"
    log_table(rows=[ {"Path": path, "Mode": d["mode"], "Owner": d["owner"], "Group": d["group"]} for path, d in dirs.items() ])
    spear.log("Finished updating Perforce dirs.")

# p4d doesn't start if its database needs to be upgraded, so we upgrade it first. Upgrading a database that is already
# up to date doesn't change anything, so it is safe to run the script again.
def start_remote_perforce_server(args, p4d_server):
    spear.log(f"Starting Perforce server '{p4d_server['name']}'...")

    if is_remote_perforce_server_running(args=args, p4d_server=p4d_server):
        spear.log("The Perforce server is already running.")
    else:
        server_dir = posixpath.dirname(p4d_server["root"])
        root_dir = shlex.quote(p4d_server["root"])
        journal_file = shlex.quote(posixpath.join(server_dir, "journals", "journal"))
        log_file = shlex.quote(posixpath.join(server_dir, "logs", "dbupgrade.log"))
        run_remote_cmd(args=args, remote_cmd=f"sudo -n -u perforce /opt/perforce/sbin/p4d -r {root_dir} -J {journal_file} -L {log_file} -xu")
        run_remote_cmd(args=args, remote_cmd=f"sudo -n p4dctl start {shlex.quote(p4d_server['name'])}")
        assert is_remote_perforce_server_running(args=args, p4d_server=p4d_server)

    spear.log(f"Finished starting Perforce server '{p4d_server['name']}'.")

# p4d-maintenance.sh runs nightly via /etc/cron.d/p4-server, but we also run it once after creating or updating a
# Perforce server, so we find out right away if it doesn't work. It appends to maintenance.log in the journals dir, and
# always returns 0, so we check the lines that it appended instead. If this script is run again, we run
# p4d-maintenance.sh again, which only creates another checkpoint.
def run_remote_perforce_maintenance(args, p4d_server):
    spear.log("Running Perforce maintenance...")

    maintenance_log_file = shlex.quote(posixpath.join(posixpath.dirname(p4d_server["root"]), "journals", "maintenance.log"))
    returncode = run_remote_cmd(args=args, remote_cmd="sudo -n test -e " + maintenance_log_file, check=False).returncode
    assert returncode in [0, 1]
    if returncode == 0:
        num_lines = int(run_remote_cmd(args=args, remote_cmd="sudo -n wc -l " + maintenance_log_file, stdout=subprocess.PIPE, text=True).stdout.split()[0])
    else:
        num_lines = 0

    # p4d-maintenance.sh calls more, which reads from stdin when stdin isn't a terminal. Over SSH, stdin is a pipe that
    # never closes, so more never exits. We redirect stdin from /dev/null, so more sees EOF right away.
    run_remote_cmd(args=args, remote_cmd="sudo -n /opt/perforce/sbin/p4d-maintenance.sh --all < /dev/null")

    new_lines = run_remote_cmd(args=args, remote_cmd=f"sudo -n tail -n +{num_lines + 1} {maintenance_log_file}", stdout=subprocess.PIPE, text=True).stdout
    spear.log_no_prefix(new_lines)
    if not any([ line.endswith(": Success") for line in new_lines.splitlines() ]):
        spear.log(f"p4d-maintenance.sh didn't log 'Success' to {maintenance_log_file}. Check the lines above, fix the problem, and try again.")
        assert False

    spear.log("Finished running Perforce maintenance.")

# We only log the remote command, because the ssh options are the same every time and would make the log too verbose.
# strict_host_key_checking is passed to ssh as StrictHostKeyChecking. Only use "accept-new" when connecting to a newly
# launched instance for the first time, because then we don't know its host key yet.
def run_remote_cmd(args, remote_cmd, check=True, strict_host_key_checking="yes", **kwargs):
    assert strict_host_key_checking in ["yes", "accept-new"]
    cmd_lines = _get_cmd_lines(cmd_args=_get_remote_ssh_cmd_args(args=args, remote_cmd=remote_cmd, strict_host_key_checking=strict_host_key_checking))
    spear.log("Executing on remote instance: ", remote_cmd)
    return subprocess.run(["ssh"] + [ arg for cmd_line in cmd_lines for arg in cmd_line ], check=check, **kwargs)


#
# AWS (via the AWS API)
#

def check_aws_caller_identity(aws_session):
    spear.log("Checking AWS caller identity...")
    sts = aws_session.client("sts")

    identity = call_aws_func(func=sts.get_caller_identity)
    spear.log("AWS caller identity:")
    log_dict(d={"Account": identity["Account"], "Arn": identity["Arn"]})

    spear.log("Finished checking AWS caller identity.")

    return identity

# We stop at the first failed check, because later checks assume earlier ones succeeded. We refuse to continue if an
# update of the instance is already in progress (see get_aws_new_instance_name(...)), and we check that args.aws_ami_id
# (the AMI for the new instance) is compatible with the instance. We set args.ssh_host to the instance's public IP
# address, so callers can run their own SSH commands afterwards. server_type is the server type that the calling
# script handles, and must match the server type in the instance's ~/.spconfig.
def check_aws_instance(args, aws_session, server_type):
    assert server_type in _server_types
    spear.log(f"Checking whether instance '{args.aws_instance_name}' can be updated...")

    # local
    check_local_ssh(args=args)

    # aws
    check_aws_caller_identity(aws_session=aws_session)
    aws_instance_desc = _get_aws_instance_desc(args=args, aws_session=aws_session)
    aws_instance = aws_instance_desc["aws_instance"]
    elastic_ip = _check_aws_elastic_ip(aws_session=aws_session, aws_instance=aws_instance)
    args.ssh_host = aws_instance["PublicIpAddress"]
    volumes = _check_aws_volumes(aws_session=aws_session, aws_instance=aws_instance)
    _check_aws_new_ami(args=args, aws_session=aws_session, aws_instance=aws_instance, volumes=volumes)
    check_aws_security_groups(args=args, aws_session=aws_session, aws_instance=aws_instance)

    # remote
    check_remote_system(args=args, aws_instance=aws_instance)
    remote_volumes = check_remote_volumes(args=args, data_volume_ids=volumes["data_volume_ids"])
    _log_volume_summary(volumes=volumes, remote_volumes=remote_volumes)
    spconfig_str = check_remote_spconfig(args=args, data_mount_points=remote_volumes["data_mount_points"], server_type=server_type)
    firewall = check_remote_firewall(args=args)

    spear.log(f"Finished checking whether instance '{args.aws_instance_name}' can be updated.")

    return {
        "aws_instance": aws_instance,
        "aws_instance_attributes": aws_instance_desc["aws_instance_attributes"],
        "elastic_ip": elastic_ip,
        "volumes": volumes,
        "remote_volumes": remote_volumes,
        "spconfig": spconfig_str,
        "firewall": firewall}

def check_aws_security_groups(args, aws_session, aws_instance):
    spear.log("Checking that security groups allow SSH from this machine...")
    ec2 = aws_session.client("ec2")

    local_public_ip = get_local_public_ip_address()

    group_ids = [ security_group["GroupId"] for security_group in aws_instance["SecurityGroups"] ]
    response = call_aws_func(func=ec2.describe_security_groups, GroupIds=group_ids)

    ssh_rules = []
    for security_group in response["SecurityGroups"]:
        for permission in security_group["IpPermissions"]:
            protocol = permission["IpProtocol"]
            if protocol == "-1" or (protocol == "tcp" and permission["FromPort"] <= args.ssh_port <= permission["ToPort"]):
                for ip_range in permission["IpRanges"]:
                    ssh_rules.append({"GroupId": security_group["GroupId"], "GroupName": security_group["GroupName"], "CidrIp": ip_range["CidrIp"], "Description": ip_range.get("Description")})
                if len(permission["PrefixListIds"]) > 0:
                    spear.log(f"Not evaluated: {security_group['GroupId']} has a prefix list rule for port {args.ssh_port}")

    spear.log(f"Found {len(ssh_rules)} rules that open port {args.ssh_port}:")
    if len(ssh_rules) == 0:
        spear.log_no_prefix("    None")
    else:
        log_table(rows=ssh_rules)

    matching_rules = [ ssh_rule for ssh_rule in ssh_rules if local_public_ip in ipaddress.ip_network(ssh_rule["CidrIp"]) ]
    spear.log(f"Found {len(matching_rules)} rules that open port {args.ssh_port} to {local_public_ip}:")
    if len(matching_rules) == 0:
        spear.log_no_prefix("    None")
        spear.log("This machine's public IP address isn't allowed to SSH to the instance. If SSH is restricted to a VPN, connect to it and try again.")
    else:
        log_table(rows=matching_rules)
    assert len(matching_rules) > 0

    spear.log("Finished checking that security groups allow SSH from this machine.")

def check_aws_old_instance(args, saved, old_instance):
    spear.log("Checking old instance...")
    
    old_instance_name = get_aws_old_instance_name(aws_instance_name=args.aws_instance_name)

    assert get_aws_tag(resource=old_instance, key="Name") in [args.aws_instance_name, old_instance_name]
    assert old_instance["State"]["Name"] in ["pending", "running", "stopping", "stopped"]
    assert old_instance["ImageId"] == saved["aws_instance"]["ImageId"]

    # If this fails, the old instance has been stopped and started again since
    # run_server_<server-type>_pre_update.py saved its files, so they might be out of date. Run
    # run_server_<server-type>_pre_update.py again.
    assert str(old_instance["LaunchTime"]) == saved["aws_instance"]["LaunchTime"]

    # We don't copy these settings to the new instance, so we require the defaults.
    assert old_instance["Placement"].get("GroupName", "") == ""
    assert old_instance["Placement"]["Tenancy"] == "default"
    assert not old_instance["HibernationOptions"]["Configured"]
    assert old_instance.get("InstanceLifecycle") is None # not a spot instance
    assert len(old_instance["NetworkInterfaces"]) == 1
    assert "KeyName" in old_instance

    # We need to stop the old instance.
    assert not saved["aws_instance_attributes"]["DisableApiStop"]

    if saved["elastic_ip"] is None:
        spear.log("Note: The old instance doesn't have an elastic IP, so the new instance will have a different public IP address.")

    spear.log("Finished checking old instance.")

# root_volume_config and each of os_volume_configs (which maps the device name of each volume that the AMI provides,
# other than the root volume, to its config) must be at least as large as the AMI's volume. The data volumes' device
# names must not be used by the AMI.
def check_aws_ami(args, aws_session, root_volume_config, os_volume_configs, data_volumes):
    spear.log(f"Checking AMI {args.aws_ami_id}...")
    ec2 = aws_session.client("ec2")

    response = call_aws_func(func=ec2.describe_images, ImageIds=[args.aws_ami_id])
    assert len(response["Images"]) == 1
    image = response["Images"][0]
    spear.log("AMI:")
    log_dict(d={"ImageId": image["ImageId"], "Name": image.get("Name"), "PlatformDetails": image["PlatformDetails"], "RootDeviceName": image["RootDeviceName"]})
    spear.log("AMI block device mappings:")
    pprint.pprint(image["BlockDeviceMappings"], sort_dicts=False)

    # EC2 only sets Platform for Windows AMIs, and every remote command assumes that the instance runs Linux.
    assert "Platform" not in image
    assert image["State"] == "available"

    image_ebs_configs = { mapping["DeviceName"]: mapping["Ebs"] for mapping in image["BlockDeviceMappings"] if "Ebs" in mapping }
    assert image["RootDeviceName"] in image_ebs_configs
    assert image["RootDeviceName"] not in os_volume_configs
    assert image_ebs_configs[image["RootDeviceName"]]["VolumeSize"] <= root_volume_config["VolumeSize"]
    for device_name, os_volume_config in os_volume_configs.items():
        if device_name not in image_ebs_configs:
            spear.log(
                f"AMI {args.aws_ami_id} doesn't provide an EBS volume as {device_name}, so we can't apply its entry in os_volume_configs. ",
                "Remove the entry, or use a different AMI, and try again.")
        assert device_name in image_ebs_configs
        assert image_ebs_configs[device_name]["VolumeSize"] <= os_volume_config["VolumeSize"]
    image_device_names = [ mapping["DeviceName"] for mapping in image["BlockDeviceMappings"] ]
    assert all([ data_volume["device_name"] not in image_device_names for data_volume in data_volumes ])

    spear.log(f"Finished checking AMI {args.aws_ami_id}.")

    return image

# The key pair's name must match the file name of --ssh-key without its extension.
def check_aws_key_pair(args, aws_session):
    ec2 = aws_session.client("ec2")
    key_name = os.path.splitext(os.path.basename(args.ssh_key))[0]
    spear.log(f"Checking key pair '{key_name}'...")
    call_aws_func(func=ec2.describe_key_pairs, KeyNames=[key_name])
    spear.log(f"Finished checking key pair '{key_name}'.")
    return key_name

# If aws_profile is specified, we use it. Otherwise, if the AWS_ACCESS_KEY_ID and AWS_SECRET_ACCESS_KEY
# environment variables are set, we use them (along with AWS_SESSION_TOKEN if it is set). To use credentials from
# the KLAM login page, paste them into ~/.aws/credentials under a [profile-name] line and specify --aws-profile, or set
# the environment variables.
def create_aws_session(aws_region, aws_profile):
    import boto3 # imported lazily because importing boto3 is slow and our usage is confined to a few functions

    spear.log("Creating AWS session...")

    env_var_names = ["AWS_ACCESS_KEY_ID", "AWS_SECRET_ACCESS_KEY", "AWS_SESSION_TOKEN"]
    if aws_profile is not None:
        spear.log("Using AWS credentials from profile: ", aws_profile)
        session = boto3.Session(profile_name=aws_profile, region_name=aws_region)
    elif any([ env_var_name in os.environ for env_var_name in env_var_names ]):
        assert "AWS_ACCESS_KEY_ID" in os.environ
        assert "AWS_SECRET_ACCESS_KEY" in os.environ
        spear.log("Using AWS credentials from environment variables: ", [ env_var_name for env_var_name in env_var_names if env_var_name in os.environ ])
        session = boto3.Session(
            aws_access_key_id=os.environ["AWS_ACCESS_KEY_ID"],
            aws_secret_access_key=os.environ["AWS_SECRET_ACCESS_KEY"],
            aws_session_token=os.environ.get("AWS_SESSION_TOKEN"),
            region_name=aws_region)
    else:
        spear.log("No --aws-profile or AWS_* environment variables. Specify --aws-profile or set the environment variables.")
        assert False

    spear.log("Finished creating AWS session.")

    return session

def get_aws_default_vpc_id(args, aws_session):
    ec2 = aws_session.client("ec2")
    response = call_aws_func(func=ec2.describe_vpcs, Filters=[{"Name": "isDefault", "Values": ["true"]}])
    if len(response["Vpcs"]) != 1:
        spear.log(f"Expected a default VPC in {args.aws_region}.")
    assert len(response["Vpcs"]) == 1
    return response["Vpcs"][0]["VpcId"]

# Returns the instance named <aws-instance-name> or <aws-instance-name>-new, or None if there is neither. A
# tools/run_server_<server-type>_create.py script launches the new instance as <aws-instance-name>-new, and renames it
# to <aws-instance-name> once it is created. Name tags aren't guaranteed to be unique, so we require at most one match.
def get_aws_instance_or_new_instance(args, aws_session):
    spear.log(f"Looking for instance '{args.aws_instance_name}'...")
    ec2 = aws_session.client("ec2")

    new_instance_name = get_aws_new_instance_name(aws_instance_name=args.aws_instance_name)
    filters = [
        {"Name": "tag:Name", "Values": [args.aws_instance_name, new_instance_name]},
        {"Name": "instance-state-name", "Values": ["pending", "running", "shutting-down", "stopping", "stopped"]}]
    response = call_aws_func(func=ec2.describe_instances, Filters=filters)
    instances = [ aws_instance for reservation in response["Reservations"] for aws_instance in reservation["Instances"] ]
    names = [ get_aws_tag(resource=aws_instance, key="Name") for aws_instance in instances ]
    spear.log(f"Found {len(instances)} instances: ", [ f"{aws_instance['InstanceId']} ({name})" for aws_instance, name in zip(instances, names) ])
    if len(instances) > 1:
        spear.log(f"Expected at most one instance named '{args.aws_instance_name}' or '{new_instance_name}'.")
    assert len(instances) <= 1

    if len(instances) == 1:
        aws_instance = instances[0]
    else:
        aws_instance = None

    spear.log(f"Finished looking for instance '{args.aws_instance_name}'.")

    return aws_instance

# Returns everything named after the instance that a tools/run_server_<server-type>_create.py script and a
# tools/run_server_<server-type>_update.py script might have created, i.e., the instances named <aws-instance-name>,
# <aws-instance-name>-new, <aws-instance-name>-old, and <aws-instance-name>-terminated, the backup plan, the volumes,
# the snapshots taken by the update script, the elastic IP, and the security group. We don't look for the recovery
# points in the AWS Backup vault, which expire on their own, or for the vault and the IAM role, which are shared. We
# refuse to destroy an instance with a volume that the create script didn't name, so we don't destroy an instance that
# the create script didn't create. If the instance named <aws-instance-name> exists, we check via SSH that its
# ~/.spconfig declares server_type. Returns None if there is nothing to destroy.
def get_aws_resources_to_destroy(args, aws_session, server_type):
    assert server_type in _server_types
    spear.log(f"Looking for resources named after '{args.aws_instance_name}'...")

    aws_instances = _get_aws_instances_to_destroy(args=args, aws_session=aws_session)
    _check_aws_instances_to_destroy(args=args, aws_session=aws_session, aws_instances=aws_instances)
    named_instances = [ aws_instance for aws_instance in aws_instances if get_aws_tag(resource=aws_instance, key="Name") == args.aws_instance_name ]
    if len(named_instances) == 1:
        _check_aws_instance_server_type(args=args, aws_session=aws_session, aws_instance=named_instances[0], server_type=server_type)
    else:
        spear.log(f"There is no instance named '{args.aws_instance_name}', so we don't check ~/.spconfig.")

    resources = {
        "aws_instances": aws_instances,
        "backup_plan": _get_aws_backup_plan_to_destroy(args=args, aws_session=aws_session),
        "volumes": _get_aws_volumes_to_destroy(args=args, aws_session=aws_session, aws_instances=aws_instances),
        "snapshots": _get_aws_snapshots_to_destroy(args=args, aws_session=aws_session, server_type=server_type),
        "elastic_ip": _get_aws_elastic_ip_to_destroy(args=args, aws_session=aws_session, aws_instances=aws_instances),
        "security_group": _get_aws_security_group_to_destroy(args=args, aws_session=aws_session)}

    get_name = lambda resource: str(get_aws_tag(resource=resource, key="Name"))
    rows = []
    rows.extend([ {"Type": "Instance", "Id": aws_instance["InstanceId"], "Name": get_name(aws_instance)} for aws_instance in sorted(resources["aws_instances"], key=get_name) ])
    if resources["backup_plan"] is not None:
        rows.append({"Type": "BackupPlan", "Id": resources["backup_plan"]["BackupPlanId"], "Name": resources["backup_plan"]["BackupPlanName"]})
    rows.extend([ {"Type": "Volume", "Id": volume["VolumeId"], "Name": get_name(volume)} for volume in sorted(resources["volumes"], key=get_name) ])
    rows.extend([ {"Type": "Snapshot", "Id": snapshot["SnapshotId"], "Name": get_name(snapshot)} for snapshot in sorted(resources["snapshots"], key=get_name) ])
    if resources["elastic_ip"] is not None:
        rows.append({"Type": "ElasticIp", "Id": resources["elastic_ip"]["PublicIp"], "Name": get_name(resources["elastic_ip"])})
    if resources["security_group"] is not None:
        rows.append({"Type": "SecurityGroup", "Id": resources["security_group"]["GroupId"], "Name": resources["security_group"]["GroupName"]})

    if len(rows) == 0:
        spear.log(f"There is nothing named after '{args.aws_instance_name}' to destroy.")
        resources = None
    else:
        spear.log("Resources to destroy:")
        log_table(rows=rows)

    spear.log(f"Finished looking for resources named after '{args.aws_instance_name}'.")

    return resources

def get_aws_old_instance(aws_session, saved):
    spear.log("Looking for old instance...")

    old_instance = _get_aws_instance_by_id(aws_session=aws_session, instance_id=saved["aws_instance"]["InstanceId"])
    spear.log("Old instance:")
    log_dict(d={
        "InstanceId": old_instance["InstanceId"],
        "Name": get_aws_tag(resource=old_instance, key="Name"),
        "State": old_instance["State"]["Name"],
        "LaunchTime": old_instance["LaunchTime"]})

    spear.log("Finished looking for old instance.")

    return old_instance

# We find the new instance by its client token, which is derived from the old instance ID and the update ID, so
# running this script again finds the same new instance instead of launching another one.
def get_aws_new_instance(args, aws_session, saved, old_instance):
    spear.log("Looking for new instance...")
    ec2 = aws_session.client("ec2")

    new_instance_name = get_aws_new_instance_name(aws_instance_name=args.aws_instance_name)

    client_token = _get_aws_client_token(saved=saved)
    response = call_aws_func(func=ec2.describe_instances, Filters=[{"Name": "client-token", "Values": [client_token]}])
    instances = [ aws_instance for reservation in response["Reservations"] for aws_instance in reservation["Instances"] ]
    assert len(instances) <= 1

    # If this fails, a different update is in progress, i.e., an update that uses the files saved by a different run
    # of run_server_<server-type>_pre_update.py. Finish or abandon that update first (see
    # get_aws_new_instance_name(...)).
    filters = [
        {"Name": "tag:Name", "Values": [new_instance_name]},
        {"Name": "instance-state-name", "Values": ["pending", "running", "shutting-down", "stopping", "stopped"]}]
    response = call_aws_func(func=ec2.describe_instances, Filters=filters)
    other_instances = [ aws_instance for reservation in response["Reservations"] for aws_instance in reservation["Instances"] if aws_instance.get("ClientToken") != client_token ]
    assert len(other_instances) == 0

    if len(instances) == 1:
        new_instance = instances[0]
        spear.log("New instance:")
        log_dict(d={
            "InstanceId": new_instance["InstanceId"],
            "Name": get_aws_tag(resource=new_instance, key="Name"),
            "State": new_instance["State"]["Name"],
            "InstanceType": new_instance["InstanceType"]})

        # If this fails, the new instance launched by an earlier run was terminated, and EC2 won't launch another one
        # with the same client token. Abandon this update (see get_aws_new_instance_name(...)), and then run
        # run_server_<server-type>_pre_update.py again to start a new one.
        assert new_instance["State"]["Name"] in ["pending", "running", "stopping", "stopped"]
        assert new_instance["ImageId"] == args.aws_ami_id
        assert new_instance["InstanceId"] != old_instance["InstanceId"]
        assert get_aws_tag(resource=new_instance, key="Name") in [new_instance_name, args.aws_instance_name]
    else:
        spear.log("No new instance found.")
        new_instance = None

    spear.log("Finished looking for new instance.")

    return new_instance

# While a run_server_<server-type>_update.py script is updating an instance named <aws-instance-name>, it first renames
# the previous instance named <aws-instance-name>-old (if there is one) to <aws-instance-name>-terminated and terminates
# it, and then renames the old instance to <aws-instance-name>-old and stops it. Then it launches a new instance named
# <aws-instance-name>-new, and once the new instance is ready, it renames the new instance to <aws-instance-name>, which
# marks the update as finished. So while an update is in progress, there is either no instance named
# <aws-instance-name>, or an instance named <aws-instance-name>-new. To finish the update, run the same
# run_server_<server-type>_update.py command again. To abandon it, terminate the new instance (if there is one), move
# the data volumes (with the same device names) and the elastic IP (if there is one) back to the old instance, rename
# the old instance to <aws-instance-name>, and start it.
def get_aws_new_instance_name(aws_instance_name):
    return aws_instance_name + "-new"

def get_aws_old_instance_name(aws_instance_name):
    return aws_instance_name + "-old"

def get_aws_terminated_instance_name(aws_instance_name):
    return aws_instance_name + "-terminated"

# Each volume that a tools/run_server_<server-type>_create.py script creates or launches is named
# <aws-instance-name>-volume-<name> (see update_aws_os_volume_names(...) and update_aws_data_volumes(...)).
def get_aws_volume_name(args, name):
    return f"{args.aws_instance_name}-volume-{name}"

def get_aws_security_group_name(args):
    return f"{args.aws_instance_name}-security-group"

def get_aws_elastic_ip_name(args):
    return f"{args.aws_instance_name}-elastic-ip"

def get_aws_backup_plan_name(args):
    return f"{args.aws_instance_name}-backup-plan"

def get_aws_backup_selection_name(args):
    return f"{args.aws_instance_name}-backup-selection"

def get_aws_tag(resource, key):
    values = [ tag["Value"] for tag in resource.get("Tags", []) if tag["Key"] == key ]
    assert len(values) <= 1
    if len(values) == 1:
        return values[0]
    else:
        return None

def get_aws_security_group_strs(aws_instance):
    return [ f"{security_group['GroupId']} ({security_group['GroupName']})" for security_group in aws_instance["SecurityGroups"] ]

def get_aws_snapshot_description(args, old_instance_id, update_id):
    return f"Before server update of {args.aws_instance_name} ({old_instance_id}, {update_id})"

# We process the existing instances from oldest to newest, so it is easy to follow what is happening in the EC2
# console: first we rename the previous old instance to <aws-instance-name>-terminated and terminate it, and then we
# rename the old instance to <aws-instance-name>-old and stop it.
def retire_aws_old_instances(args, aws_session, saved, old_instance):
    spear.log("Retiring old instances...")

    _terminate_aws_previous_old_instance(args=args, aws_session=aws_session, saved=saved)
    _rename_aws_old_instance(args=args, aws_session=aws_session, old_instance_id=old_instance["InstanceId"])
    _stop_aws_old_instance(aws_session=aws_session, old_instance_id=old_instance["InstanceId"])

    spear.log("Finished retiring old instances.")

def update_aws_new_instance(args, aws_session, saved, old_instance, new_instance):
    spear.log("Updating new instance via the AWS API...")

    if new_instance is None:
        _launch_aws_new_instance(args=args, aws_session=aws_session, saved=saved, old_instance=old_instance)
        new_instance = get_aws_new_instance(args=args, aws_session=aws_session, saved=saved, old_instance=old_instance)
        assert new_instance is not None

    # The instance type can only be changed while the instance is stopped, and we only attach the data volumes while
    # the new instance is stopped, so we stop it after its first boot, unless the data volumes are already attached.
    data_volume_instance_ids = _check_aws_data_volumes(aws_session=aws_session, saved=saved, old_instance=old_instance, new_instance=new_instance)
    if any([ instance_id != new_instance["InstanceId"] for instance_id in data_volume_instance_ids.values() ]):
        _stop_aws_new_instance_after_first_boot(aws_session=aws_session, new_instance=new_instance)

    _update_aws_new_instance_type(aws_session=aws_session, old_instance=old_instance, new_instance_id=new_instance["InstanceId"])
    _update_aws_new_instance_volumes(aws_session=aws_session, saved=saved, new_instance_id=new_instance["InstanceId"])
    _update_aws_new_instance_options(aws_session=aws_session, old_instance=old_instance, new_instance_id=new_instance["InstanceId"])
    new_instance = _get_aws_instance_by_id(aws_session=aws_session, instance_id=new_instance["InstanceId"])

    spear.log("Finished updating new instance via the AWS API.")

    return new_instance

def move_aws_data_volumes(args, aws_session, saved, old_instance, new_instance):
    spear.log("Moving data volumes to new instance...")

    data_volume_instance_ids = _check_aws_data_volumes(aws_session=aws_session, saved=saved, old_instance=old_instance, new_instance=new_instance)
    _create_aws_snapshots(args=args, aws_session=aws_session, saved=saved, old_instance_id=old_instance["InstanceId"], new_instance_id=new_instance["InstanceId"], data_volume_instance_ids=data_volume_instance_ids)
    _detach_aws_data_volumes(aws_session=aws_session, old_instance_id=old_instance["InstanceId"], data_volume_instance_ids=data_volume_instance_ids)
    _attach_aws_data_volumes(aws_session=aws_session, saved=saved, new_instance_id=new_instance["InstanceId"])
    _check_aws_data_volumes(aws_session=aws_session, saved=saved, old_instance=old_instance, new_instance=new_instance)
    _start_aws_new_instance(aws_session=aws_session, new_instance_id=new_instance["InstanceId"])
    _associate_aws_elastic_ip(aws_session=aws_session, saved=saved, new_instance_id=new_instance["InstanceId"])
    new_instance = _get_aws_instance_by_id(aws_session=aws_session, instance_id=new_instance["InstanceId"])

    spear.log("Finished moving data volumes to new instance.")

    return new_instance

# We rename the new instance last, because that marks the update as finished (see get_aws_new_instance_name(...)).
def finish_aws_server_update(args, aws_session, saved, old_instance, new_instance):
    spear.log("Cleaning up and renaming new instance...")

    _update_aws_old_instance_volumes(aws_session=aws_session, saved=saved, old_instance_id=old_instance["InstanceId"])
    _delete_aws_previous_snapshots(args=args, aws_session=aws_session, saved=saved, old_instance_id=old_instance["InstanceId"])
    _update_aws_new_instance_protection(aws_session=aws_session, saved=saved, new_instance_id=new_instance["InstanceId"])
    rename_aws_new_instance(args=args, aws_session=aws_session, new_instance_id=new_instance["InstanceId"])

    spear.log("Finished cleaning up and renaming new instance.")

# If security_group_names is empty, we create a security group named <aws-instance-name>-security-group in the default
# VPC, which opens each of ports to this machine's public IP address. Otherwise, we use the security groups with these
# names in the default VPC. Returns the IDs of the security groups for the new instance.
def update_aws_security_groups(args, aws_session, vpc_id, local_public_ip_address, security_group_names, ports):
    spear.log("Updating security groups...")
    ec2 = aws_session.client("ec2")

    if len(security_group_names) > 0:
        response = call_aws_func(func=ec2.describe_security_groups, Filters=[{"Name": "vpc-id", "Values": [vpc_id]}, {"Name": "group-name", "Values": security_group_names}])
        assert sorted([ security_group["GroupName"] for security_group in response["SecurityGroups"] ]) == sorted(security_group_names)
        security_group_ids = [ security_group["GroupId"] for security_group in response["SecurityGroups"] ]
    else:
        security_group_name = get_aws_security_group_name(args=args)
        response = call_aws_func(func=ec2.describe_security_groups, Filters=[{"Name": "vpc-id", "Values": [vpc_id]}, {"Name": "group-name", "Values": [security_group_name]}])
        assert len(response["SecurityGroups"]) <= 1
        if len(response["SecurityGroups"]) == 0:
            response = call_aws_func(
                func=ec2.create_security_group,
                GroupName=security_group_name,
                Description=f"Security group for {args.aws_instance_name}",
                VpcId=vpc_id,
                TagSpecifications=[{"ResourceType": "security-group", "Tags": [{"Key": "Name", "Value": security_group_name}]}])
            security_group_id = response["GroupId"]
            wait_for_aws(aws_session=aws_session, waiter_name="security_group_exists", GroupIds=[security_group_id])
            response = call_aws_func(func=ec2.describe_security_groups, GroupIds=[security_group_id])
        security_group = response["SecurityGroups"][0]

        assert local_public_ip_address.version == 4
        cidr_ip = f"{local_public_ip_address}/32"
        for port in ports:
            matching_permissions = [
                permission for permission in security_group["IpPermissions"]
                if permission["IpProtocol"] == "tcp" and permission["FromPort"] == port and permission["ToPort"] == port and
                cidr_ip in [ ip_range["CidrIp"] for ip_range in permission["IpRanges"] ] ]
            if len(matching_permissions) == 0:
                call_aws_func(
                    func=ec2.authorize_security_group_ingress,
                    GroupId=security_group["GroupId"],
                    IpPermissions=[{"IpProtocol": "tcp", "FromPort": port, "ToPort": port, "IpRanges": [{"CidrIp": cidr_ip, "Description": f"Opened for {args.aws_instance_name}"}]}])
            else:
                spear.log(f"{security_group['GroupId']} already opens port {port} to {cidr_ip}.")
        security_group_ids = [security_group["GroupId"]]

    spear.log("Security groups: ", security_group_ids)
    spear.log("Finished updating security groups.")

    return security_group_ids

# We launch the new instance, named <aws-instance-name>-new, in the default VPC, and EC2 chooses its availability zone.
# The volumes provided by the AMI are deleted when the instance is terminated (see os_volume_configs in
# check_aws_ami(...)). Like the update scripts, we launch the new instance with the console's default instance type,
# because launching some instance types directly can be denied, and we change its type afterwards (see
# update_aws_instance_type(...)).
def launch_aws_instance(args, aws_session, image, key_name, security_group_ids, instance_metadata_options, root_volume_config, os_volume_configs):
    spear.log("Launching new instance...")
    ec2 = aws_session.client("ec2")

    new_instance_name = get_aws_new_instance_name(aws_instance_name=args.aws_instance_name)
    volume_configs = {image["RootDeviceName"]: root_volume_config, **os_volume_configs}
    response = call_aws_func(
        func=ec2.run_instances,
        ImageId=args.aws_ami_id,
        InstanceType=_launch_instance_type,
        MinCount=1,
        MaxCount=1,
        KeyName=key_name,
        SecurityGroupIds=security_group_ids,
        EbsOptimized=True,
        MetadataOptions=instance_metadata_options,
        BlockDeviceMappings=[ {"DeviceName": device_name, "Ebs": {**volume_config, "DeleteOnTermination": True}} for device_name, volume_config in volume_configs.items() ],
        TagSpecifications=[{"ResourceType": "instance", "Tags": [{"Key": "Name", "Value": new_instance_name}]}])
    assert len(response["Instances"]) == 1
    instance_id = response["Instances"][0]["InstanceId"]

    # EC2 is eventually consistent, so the new instance might not be visible right after we launch it.
    wait_for_aws(aws_session=aws_session, waiter_name="instance_exists", InstanceIds=[instance_id])

    spear.log("Finished launching new instance.")

    return instance_id

# The instance type can only be changed while the instance is stopped, so if the instance doesn't have instance_type yet,
# we stop it after its first boot, change its type, and start it again. Returns the running instance.
def update_aws_instance_type(aws_session, instance_id, instance_type):
    spear.log("Updating instance type...")
    ec2 = aws_session.client("ec2")

    aws_instance = _get_aws_instance_by_id(aws_session=aws_session, instance_id=instance_id)
    if aws_instance["InstanceType"] != instance_type:
        _stop_aws_new_instance_after_first_boot(aws_session=aws_session, new_instance=aws_instance)
        call_aws_func(func=ec2.modify_instance_attribute, InstanceId=instance_id, InstanceType={"Value": instance_type})
        wait_for_aws_instance(aws_session=aws_session, instance_id=instance_id, condition_func=lambda aws_instance: aws_instance["InstanceType"] == instance_type)
    else:
        spear.log(f"The instance already has instance type {instance_type}.")
    _start_aws_new_instance(aws_session=aws_session, new_instance_id=instance_id)
    aws_instance = wait_for_aws_instance(
        aws_session=aws_session, instance_id=instance_id, condition_func=lambda aws_instance: aws_instance["State"]["Name"] == "running" and "PublicIpAddress" in aws_instance)
    spear.log(f"Instance type: {aws_instance['InstanceType']} (EbsOptimized: {aws_instance['EbsOptimized']})")

    spear.log("Finished updating instance type.")

    return aws_instance

# We name each volume that the instance was launched with from the AMI after its mount point, e.g., the volume mounted
# at / is named <aws-instance-name>-volume-os-root, and the volume mounted at /var/lib/foo is named
# <aws-instance-name>-volume-os-var-lib-foo. A volume that isn't mounted is named after its device instead, e.g.,
# <aws-instance-name>-volume-os-xvdk. We can't name them with TagSpecifications in run_instances(...), because it gives
# every volume the same tags.
def update_aws_os_volume_names(args, aws_session, aws_instance, os_volume_mount_points):
    spear.log("Updating OS volume names...")
    ec2 = aws_session.client("ec2")

    device_names = { mapping["Ebs"]["VolumeId"]: mapping["DeviceName"] for mapping in aws_instance["BlockDeviceMappings"] }
    for volume_id, mount_point in os_volume_mount_points.items():
        if mount_point is None:
            volume_name = get_aws_volume_name(args=args, name="os-" + posixpath.basename(device_names[volume_id]))
        elif mount_point == "/":
            volume_name = get_aws_volume_name(args=args, name="os-root")
        else:
            volume_name = get_aws_volume_name(args=args, name="os-" + mount_point.strip("/").replace("/", "-"))
        volume = call_aws_func(func=ec2.describe_volumes, VolumeIds=[volume_id])["Volumes"][0]
        if get_aws_tag(resource=volume, key="Name") == volume_name:
            spear.log(f"Volume {volume_id} ({device_names[volume_id]}) is already named '{volume_name}'.")
        else:
            spear.log(f"Naming volume {volume_id} ({device_names[volume_id]}): ", volume_name)
            call_aws_func(func=ec2.create_tags, Resources=[volume_id], Tags=[{"Key": "Name", "Value": volume_name}])

    spear.log("Finished updating OS volume names.")

# data_volumes is a list of dicts, each with a name (e.g., "data", which names the volume
# <aws-instance-name>-volume-data), a mount_point, a device_name, and a size in GiB. Returns the data volume IDs, in the
# same order as data_volumes. We find each data volume by its Name tag, so running a create script again finds the same
# data volumes instead of creating more. The data volumes aren't deleted when the instance is terminated, so they must
# be in the same availability zone as the instance.
def update_aws_data_volumes(args, aws_session, aws_instance, data_volumes, data_volume_config):
    spear.log("Updating data volumes...")
    ec2 = aws_session.client("ec2")

    instance_id = aws_instance["InstanceId"]
    availability_zone = aws_instance["Placement"]["AvailabilityZone"]
    data_volume_ids = []
    for data_volume in data_volumes:
        assert not data_volume["name"].startswith("os-")
        volume_name = get_aws_volume_name(args=args, name=data_volume["name"])
        filters = [{"Name": "tag:Name", "Values": [volume_name]}, {"Name": "status", "Values": ["creating", "available", "in-use"]}]
        response = call_aws_func(func=ec2.describe_volumes, Filters=filters)
        assert len(response["Volumes"]) <= 1
        if len(response["Volumes"]) == 0:
            response = call_aws_func(
                func=ec2.create_volume,
                AvailabilityZone=availability_zone,
                Size=data_volume["size"],
                **data_volume_config,
                TagSpecifications=[{"ResourceType": "volume", "Tags": [{"Key": "Name", "Value": volume_name}]}])
            volume_id = response["VolumeId"]
        else:
            volume_id = response["Volumes"][0]["VolumeId"]
            spear.log(f"Data volume '{volume_name}' already exists: ", volume_id)

        volume = call_aws_func(func=ec2.describe_volumes, VolumeIds=[volume_id])["Volumes"][0]
        if volume["AvailabilityZone"] != availability_zone:
            spear.log(
                f"Data volume {volume_id} is in {volume['AvailabilityZone']}, but the instance is in {availability_zone}. ",
                "Delete the data volume or the instance, and try again.")
        assert volume["AvailabilityZone"] == availability_zone
        assert [volume["Size"], volume["VolumeType"], volume["Iops"], volume["Throughput"]] == [data_volume["size"], data_volume_config["VolumeType"], data_volume_config["Iops"], data_volume_config["Throughput"]]

        attachments = volume["Attachments"]
        if len(attachments) == 0:
            wait_for_aws(aws_session=aws_session, waiter_name="volume_available", VolumeIds=[volume_id])
            call_aws_func(func=ec2.attach_volume, Device=data_volume["device_name"], InstanceId=instance_id, VolumeId=volume_id)
            wait_for_aws(aws_session=aws_session, waiter_name="volume_in_use", VolumeIds=[volume_id])
        else:
            assert len(attachments) == 1
            assert [attachments[0]["InstanceId"], attachments[0]["Device"]] == [instance_id, data_volume["device_name"]]
            spear.log(f"Data volume {volume_id} is already attached to {instance_id} as {data_volume['device_name']}.")

        data_volume_ids.append(volume_id)

    # EC2 is eventually consistent, so the instance might not list the data volumes right after we attach them.
    wait_for_aws_instance(
        aws_session=aws_session,
        instance_id=instance_id,
        condition_func=lambda aws_instance: all([ volume_id in [ mapping["Ebs"]["VolumeId"] for mapping in aws_instance["BlockDeviceMappings"] ] for volume_id in data_volume_ids ]))

    spear.log("Finished updating data volumes.")

    return data_volume_ids

# A tools/run_server_<server-type>_create.py script renames the new instance last, because that marks it as created.
def rename_aws_new_instance(args, aws_session, new_instance_id):
    spear.log(f"Renaming new instance to '{args.aws_instance_name}'...")
    ec2 = aws_session.client("ec2")
    new_instance = _get_aws_instance_by_id(aws_session=aws_session, instance_id=new_instance_id)
    if get_aws_tag(resource=new_instance, key="Name") != args.aws_instance_name:
        call_aws_func(func=ec2.create_tags, Resources=[new_instance_id], Tags=[{"Key": "Name", "Value": args.aws_instance_name}])
    spear.log(f"Finished renaming new instance to '{args.aws_instance_name}'.")

# resources must be returned by get_aws_resources_to_destroy(...). We delete the backup plan first, so AWS Backup
# doesn't start a backup while we are destroying the instances. Terminating the instances deletes the volumes that they
# were launched with from the AMI, and detaches the data volumes. If this fails, it is safe to run the destroy script
# again.
def destroy_aws_resources(args, aws_session, resources):
    spear.log(f"Destroying resources named after '{args.aws_instance_name}'...")

    if resources["backup_plan"] is not None:
        _delete_aws_backup_plan(aws_session=aws_session, backup_plan=resources["backup_plan"])
    if len(resources["aws_instances"]) > 0:
        _terminate_aws_instances(args=args, aws_session=aws_session, aws_instances=resources["aws_instances"])
    _delete_aws_volumes(args=args, aws_session=aws_session)
    _delete_aws_snapshots(aws_session=aws_session, snapshots=resources["snapshots"])
    if resources["elastic_ip"] is not None:
        _release_aws_elastic_ip(aws_session=aws_session, elastic_ip=resources["elastic_ip"])
    if resources["security_group"] is not None:
        _delete_aws_security_group(aws_session=aws_session, security_group=resources["security_group"])

    spear.log(f"Finished destroying resources named after '{args.aws_instance_name}'.")

def log_aws_new_instance(args, aws_session, saved, new_instance_id, remote_volumes):
    ec2 = aws_session.client("ec2")
    new_instance = _get_aws_instance_by_id(aws_session=aws_session, instance_id=new_instance_id)
    block_device_mappings = { mapping["Ebs"]["VolumeId"]: mapping for mapping in new_instance["BlockDeviceMappings"] }
    response = call_aws_func(func=ec2.describe_volumes, VolumeIds=sorted(block_device_mappings.keys()))

    spear.log("New instance:")
    log_dict(d={
        "InstanceId": new_instance["InstanceId"],
        "Name": get_aws_tag(resource=new_instance, key="Name"),
        "InstanceType": new_instance["InstanceType"],
        "ImageId": new_instance["ImageId"],
        "PublicIpAddress": new_instance["PublicIpAddress"],
        "SecurityGroups": get_aws_security_group_strs(aws_instance=new_instance),
        "OS": get_remote_os_name(args=args)})
    for title, include_data_volumes in [("EBS volumes that were moved from the old instance:", True), ("EBS volumes provided by the new AMI:", False)]:
        spear.log(title)
        log_volume_table(
            volumes=[ volume for volume in response["Volumes"] if (volume["VolumeId"] in saved["data_volume_ids"]) == include_data_volumes ],
            block_device_mappings=block_device_mappings,
            block_devices_by_serial=remote_volumes["block_devices_by_serial"])

# EC2 is eventually consistent, so right after we change an instance, describe_instances might still return its old
# state for a short time. So we wait until condition_func returns True for the instance, and then we return it.
def wait_for_aws_instance(aws_session, instance_id, condition_func):
    spear.log(f"Waiting for instance {instance_id} to be updated (up to {_poll_attempts * _poll_delay_seconds / 60:.0f} minutes)...")
    updated = False
    for attempt in range(_poll_attempts):
        aws_instance = _get_aws_instance_by_id(aws_session=aws_session, instance_id=instance_id)
        if condition_func(aws_instance):
            updated = True
            break
        time.sleep(_poll_delay_seconds)
    if not updated:
        spear.log(
            f"Timed out waiting for instance {instance_id} to be updated. ",
            "In the EC2 console, check whether the change requested above has been applied to the instance, and try again.")
        assert False
    spear.log(f"Finished waiting for instance {instance_id} to be updated.")
    return aws_instance

# Each waiter raises a WaiterError if it times out, or if a resource reaches a state that the waiter treats as a
# failure (e.g., if an instance that we're waiting to stop is terminated). Either way, it is safe to run this script
# again once the problem is fixed, so we log what to check in the EC2 console.
def wait_for_aws(aws_session, waiter_name, **kwargs):
    import botocore.exceptions # imported lazily because importing botocore is slow and our usage is confined to a few functions

    ec2 = aws_session.client("ec2")
    failure_messages = {
        "instance_exists": "In the EC2 console, check whether the new instance exists, and try again.",
        "instance_running": "In the EC2 console, check the instance's state and the State transition reason on its Details tab, and try again.",
        "instance_status_ok": "In the EC2 console, check the instance's status checks on its Status and alarms tab, and try again.",
        "instance_stopped": "In the EC2 console, check the instance's state, and try again. If it is stuck stopping, first choose Instance state > Force stop instance, and leave Skip OS shutdown unchecked, so the OS still tries to shut down cleanly.",
        "instance_terminated": "In the EC2 console, check the instance's state, and try again. If it is stuck shutting down, EC2 forces it to terminate within a few hours.",
        "security_group_exists": "In the EC2 console, check whether the security group exists under Network & Security > Security Groups, and try again.",
        "snapshot_completed": "In the EC2 console, check the status and progress of the snapshots under Elastic Block Store > Snapshots, and try again. Running this script again keeps waiting for pending snapshots, and replaces snapshots that failed.",
        "volume_available": "In the EC2 console, check the state of the data volumes under Elastic Block Store > Volumes, and try again once they are available.",
        "volume_in_use": "In the EC2 console, check the state of the data volumes under Elastic Block Store > Volumes, and try again once they are attached to the new instance."}
    failure_message = failure_messages[waiter_name]

    waiter = ec2.get_waiter(waiter_name)
    waiter_config = kwargs.get("WaiterConfig", {})
    max_wait_seconds = waiter_config.get("Delay", waiter.config.delay) * waiter_config.get("MaxAttempts", waiter.config.max_attempts)
    spear.log(f"Waiting for {waiter_name} (up to {max_wait_seconds / 60:.0f} minutes)...")
    try:
        waiter.wait(**kwargs)
    except botocore.exceptions.WaiterError:
        spear.log(f"Failed or timed out waiting for {waiter_name}. {failure_message}")
        raise
    spear.log(f"Finished waiting for {waiter_name}.")

def call_aws_func(func, **kwargs):
    service_name = func.__self__.meta.service_model.service_name
    if len(kwargs) == 0:
        spear.log(f"Calling: {service_name}.{func.__name__}()")
    else:
        spear.log(f"Calling: {service_name}.{func.__name__}(")
        lines = []
        for key, value in kwargs.items():
            indent = " " * (4 + len(key) + 1)
            value_str = pprint.pformat(value, sort_dicts=False, width=120 - len(indent)).replace("\n", "\n" + indent)
            lines.append(f"    {key}={value_str}")
        spear.log_no_prefix(",\n".join(lines), ")")
    return func(**kwargs)


#
# Common
#

# EBS NVMe devices report the volume ID without its hyphen as the device serial number.
def get_block_devices_by_serial(lsblk_str):
    block_devices = json.loads(lsblk_str)["blockdevices"]
    return { block_device["serial"]: block_device for block_device in block_devices if block_device["serial"] is not None }

# Returns a dict that maps each volume ID to the lsblk description of the block device that holds its filesystem. We
# expect the filesystem to be either directly on the disk or on the disk's only partition.
def get_filesystem_devices(lsblk_str, volume_ids):
    block_devices_by_serial = get_block_devices_by_serial(lsblk_str=lsblk_str)
    filesystem_devices = {}
    for volume_id in volume_ids:
        assert volume_id.replace("-", "") in block_devices_by_serial
        disk = block_devices_by_serial[volume_id.replace("-", "")]
        if "children" in disk:
            assert len(disk["children"]) == 1
            filesystem_device = disk["children"][0]
            assert "children" not in filesystem_device
        else:
            filesystem_device = disk
        assert filesystem_device["type"] in ["disk", "part"]
        filesystem_devices[volume_id] = filesystem_device
    return filesystem_devices

# Returns a list of the non-comment lines in /etc/fstab, each with its whitespace-separated fields.
def get_fstab_entries(fstab_str):
    fstab_entries = []
    for line in fstab_str.splitlines():
        fields = line.split()
        if len(fields) > 0 and not fields[0].startswith("#"):
            assert len(fields) >= 4
            fstab_entries.append({"line": line, "fields": fields})
    return fstab_entries

# Returns the rules from iptables-save output (or a file written by it) without comments and packet/byte counters,
# so rules from different sources can be compared.
def get_firewall_rules(rules_str):
    lines = []
    for line in rules_str.splitlines():
        if line.strip() == "" or line.startswith("#"):
            continue
        lines.append(re.sub(r" \[\d+:\d+\]$", "", line))
    return lines

# Returns the release (e.g., "2026.1") and the build number from the "Rev. " line of p4d -V, e.g.,
# "Rev. P4D/LINUX26X86_64/2026.1/2972966 (2026/03/04).".
def get_p4d_release_and_build(p4d_version):
    fields = p4d_version.split()[1].split("/")
    assert len(fields) == 4
    assert re.fullmatch(r"\d+\.\d+", fields[2])
    assert re.fullmatch(r"\d+", fields[3])
    return fields[2], int(fields[3])

# Log a dict as aligned "key: value" lines, indented under the preceding spear.log(...) line. If a value is a list,
# we log each item on its own line, aligned with the other values.
def log_dict(d):
    width = max([ len(key) for key in d.keys() ])
    for key, value in d.items():
        values = value if isinstance(value, list) else [value]
        if len(values) == 0:
            spear.log_no_prefix("    ", f"{key}:")
        else:
            spear.log_no_prefix("    ", f"{key}:".ljust(width + 1), " ", values[0])
        for v in values[1:]:
            spear.log_no_prefix("    ", "".ljust(width + 1), " ", v)

# Log a list of dicts that all have the same keys as a table with aligned columns and a header row, indented under
# the preceding spear.log(...) line. Columns are in the same order as the first dict's keys.
def log_table(rows):
    assert len(rows) > 0
    keys = list(rows[0].keys())
    assert all([ set(row.keys()) == set(keys) for row in rows ])
    widths = { key: max([len(key)] + [ len(str(row[key])) for row in rows ]) for key in keys }
    spear.log_no_prefix("    ", "  ".join([ key.ljust(widths[key]) for key in keys ]).rstrip())
    for row in rows:
        spear.log_no_prefix("    ", "  ".join([ str(row[key]).ljust(widths[key]) for key in keys ]).rstrip())

# Logs each volume's AWS device name along with its Linux device, mount points, and the UUIDs of its mounted filesystems
# on the instance. block_device_mappings maps each volume ID to the instance's block device mapping for that volume, and
# reasons optionally maps each volume ID to a string that we log in a Reason column.
def log_volume_table(volumes, block_device_mappings, block_devices_by_serial, reasons=None):
    rows = []
    for volume in sorted(volumes, key=lambda volume: block_device_mappings[volume["VolumeId"]]["DeviceName"]):
        volume_id = volume["VolumeId"]
        assert volume_id.replace("-", "") in block_devices_by_serial
        disk = block_devices_by_serial[volume_id.replace("-", "")]
        mounted_block_devices = [ block_device for block_device in [disk] + disk.get("children", []) if any([ mount_point is not None for mount_point in block_device["mountpoints"] ]) ]
        mount_points = [ mount_point for block_device in mounted_block_devices for mount_point in block_device["mountpoints"] if mount_point is not None ]
        uuids = [ block_device["uuid"] for block_device in mounted_block_devices if block_device["uuid"] is not None ]
        row = {
            "VolumeId": volume_id,
            "Name": get_aws_tag(resource=volume, key="Name"),
            "DeviceName": block_device_mappings[volume_id]["DeviceName"],
            "LinuxDevice": disk["path"],
            "Size": f"{volume['Size']} GiB",
            "MountPoints": ", ".join(mount_points),
            "UUIDs": ", ".join(uuids)}
        if reasons is not None and volume_id in reasons:
            row["Reason"] = reasons[volume_id]
        rows.append(row)
    if len(rows) == 0:
        spear.log_no_prefix("    None")
    else:
        log_table(rows=rows)


#
# Private local
#

def _get_local_perforce_output_dir(args):
    return spear.path.realpath(get_local_output_dir(args=args), "perforce")

def _get_local_perforce_backup_file(args, path):
    assert posixpath.isabs(path)
    return spear.path.realpath(_get_local_perforce_output_dir(args=args), *path.split(posixpath.sep)[1:])


#
# Private remote
#

def _check_remote_ssh_connection(args):
    spear.log(f"Checking SSH connection to {args.ssh_user}@{args.ssh_host}...")
    run_remote_cmd(args=args, remote_cmd="true")
    spear.log(f"Finished checking SSH connection to {args.ssh_user}@{args.ssh_host}.")
    spear.log("Checking passwordless sudo...")
    run_remote_cmd(args=args, remote_cmd="sudo -n true")
    spear.log("Finished checking passwordless sudo.")

def _get_remote_ssh_cmd_args(args, remote_cmd, strict_host_key_checking):
    # BatchMode prevents password prompts, and StrictHostKeyChecking=yes prevents us from silently trusting (and
    # recording) an unknown host key, so this never modifies ~/.ssh/known_hosts (StrictHostKeyChecking=accept-new
    # records an unknown host key, but still refuses a changed one). LogLevel=ERROR hides the server's login banner
    # and informational warnings, but still shows errors.
    return {
        "-i": os.path.expanduser(args.ssh_key),
        "-p": args.ssh_port,
        "-o": ["BatchMode=yes", f"StrictHostKeyChecking={strict_host_key_checking}", "ConnectTimeout=10", "LogLevel=ERROR"],
        f"{args.ssh_user}@{args.ssh_host}": None,
        remote_cmd: None}

def _get_remote_filesystem_size(args, mount_point):
    lines = run_remote_cmd(args=args, remote_cmd="sudo -n df -B1 --output=size " + shlex.quote(mount_point), stdout=subprocess.PIPE, text=True).stdout.splitlines()
    assert len(lines) == 2
    return int(lines[1])

def _is_remote_path_under_any_dir(path, dirs):
    return any([ path == dir_path or path.startswith(dir_path + posixpath.sep) for dir_path in dirs ])

def _restore_remote_fstab(args, saved, data_mount_points):
    spear.log("Restoring /etc/fstab entries for data volumes...")

    fstab_str = run_remote_cmd(args=args, remote_cmd="sudo -n cat /etc/fstab", stdout=subprocess.PIPE, text=True).stdout
    fstab_entries = get_fstab_entries(fstab_str=fstab_str)
    saved_fstab_entries = [ fstab_entry for fstab_entry in get_fstab_entries(fstab_str=saved["fstab"]) if fstab_entry["fields"][1] in data_mount_points ]
    assert sorted([ fstab_entry["fields"][1] for fstab_entry in saved_fstab_entries ]) == sorted(data_mount_points)

    # Each data mount point must either be missing from the new /etc/fstab, or have exactly the same entry.
    missing_lines = []
    for saved_fstab_entry in saved_fstab_entries:
        matching_fstab_entries = [ fstab_entry for fstab_entry in fstab_entries if fstab_entry["fields"][1] == saved_fstab_entry["fields"][1] ]
        if len(matching_fstab_entries) == 0:
            missing_lines.append(saved_fstab_entry["line"])
        else:
            assert len(matching_fstab_entries) == 1
            assert matching_fstab_entries[0]["fields"] == saved_fstab_entry["fields"]

    if len(missing_lines) == 0:
        spear.log("/etc/fstab already has entries for all data mount points.")
    else:
        spear.log("Adding entries to /etc/fstab:")
        for line in missing_lines:
            log_dict(d={"Line": line})
        run_remote_cmd(args=args, remote_cmd="sudo -n test -e /etc/fstab.bak-server-update || sudo -n cp -a /etc/fstab /etc/fstab.bak-server-update")
        text = ""
        if fstab_str != "" and not fstab_str.endswith("\n"):
            text = "\n"
        text = text + "\n".join(missing_lines) + "\n"
        run_remote_cmd(args=args, remote_cmd="sudo -n tee -a /etc/fstab > /dev/null", input=text.encode())

    # We check whether every data mount point is mounted separately, in case an earlier run added the entries but
    # failed before mounting them.
    returncodes = [ run_remote_cmd(args=args, remote_cmd="sudo -n mountpoint -q " + shlex.quote(mount_point), check=False).returncode for mount_point in data_mount_points ]
    if all([ returncode == 0 for returncode in returncodes ]):
        spear.log("All data mount points are mounted.")
    else:
        run_remote_cmd(args=args, remote_cmd="sudo -n mkdir -p -- " + shlex.join(data_mount_points))
        run_remote_cmd(args=args, remote_cmd="sudo -n systemctl daemon-reload && sudo -n mount -a")
        for mount_point in data_mount_points:
            run_remote_cmd(args=args, remote_cmd="sudo -n mountpoint -q " + shlex.quote(mount_point))

    spear.log("Finished restoring /etc/fstab entries for data volumes.")

# We add each saved rule that is missing from the new instance's rules file after the saved rule that precedes it. We
# only add rules that accept incoming traffic (e.g., opening port 5432 for remote SPEAR rendering), and we keep any
# rules that the new AMI added.
def _restore_remote_firewall(args, saved):
    spear.log("Restoring firewall rules...")

    if len(saved["firewall"]) > 0:
        run_remote_cmd(args=args, remote_cmd="test -d /etc/iptables")

        restore_cmds = {"rules.v4": "iptables-restore", "rules.v6": "ip6tables-restore"}
        save_cmds = {"rules.v4": "iptables-save", "rules.v6": "ip6tables-save"}
        reload = False
        for file_name, saved_rules_str in saved["firewall"].items():
            rules_file = posixpath.join("/etc/iptables", file_name)
            rules_str = run_remote_cmd(args=args, remote_cmd="sudo -n cat " + rules_file, stdout=subprocess.PIPE, text=True).stdout
            saved_rules = get_firewall_rules(rules_str=saved_rules_str)
            rules = get_firewall_rules(rules_str=rules_str)

            for rule in rules:
                if rule not in saved_rules:
                    spear.log(f"Note: {rules_file} on the new instance has a rule that the old instance didn't have: {rule}")

            missing_rules = [ rule for rule in saved_rules if rule not in rules ]
            if len(missing_rules) == 0:
                spear.log(f"{rules_file} already has all saved rules.")
            else:
                lines = rules_str.splitlines()
                for rule in missing_rules:
                    assert re.fullmatch(r"-A INPUT .* -j ACCEPT", rule)
                    index = saved_rules.index(rule)
                    assert index > 0
                    anchor_indices = [ i for i, line in enumerate(lines) if get_firewall_rules(rules_str=line) == [saved_rules[index - 1]] ]
                    assert len(anchor_indices) == 1
                    spear.log(f"Adding rule to {rules_file} after '{saved_rules[index - 1]}': {rule}")
                    lines.insert(anchor_indices[0] + 1, rule)
                new_rules_str = "\n".join(lines) + "\n"
                assert all([ rule in get_firewall_rules(rules_str=new_rules_str) for rule in saved_rules ])

                new_rules_file = rules_file + ".server-update-new"
                backup_rules_file = rules_file + ".bak-server-update"
                run_remote_cmd(args=args, remote_cmd="sudo -n tee " + new_rules_file + " > /dev/null", input=new_rules_str.encode())
                run_remote_cmd(args=args, remote_cmd=f"sudo -n {restore_cmds[file_name]} --test {new_rules_file}")
                run_remote_cmd(args=args, remote_cmd=f"sudo -n test -e {backup_rules_file} || sudo -n cp -a {rules_file} {backup_rules_file}")
                run_remote_cmd(args=args, remote_cmd=f"sudo -n cp {new_rules_file} {rules_file} && sudo -n rm {new_rules_file}")

            # We compare with the live rules separately, in case an earlier run updated the file but failed before
            # reloading it.
            rules_str = run_remote_cmd(args=args, remote_cmd="sudo -n cat " + rules_file, stdout=subprocess.PIPE, text=True).stdout
            live_rules_str = run_remote_cmd(args=args, remote_cmd="sudo -n " + save_cmds[file_name], stdout=subprocess.PIPE, text=True).stdout
            if get_firewall_rules(rules_str=rules_str) != get_firewall_rules(rules_str=live_rules_str):
                reload = True

        if reload:
            run_remote_cmd(args=args, remote_cmd="sudo -n netfilter-persistent reload")
        check_remote_firewall(args=args)
    else:
        spear.log("No saved firewall rules.")

    spear.log("Finished restoring firewall rules.")

# See get_remote_spconfig(...) for the ~/.spconfig format.
def _restore_remote_spconfig(args, saved, data_mount_points, server_type):
    spear.log("Restoring ~/.spconfig and its symlinks...")

    remote_home_dir = run_remote_cmd(args=args, remote_cmd="echo \"$HOME\"", stdout=subprocess.PIPE, text=True).stdout.strip()
    assert posixpath.isabs(remote_home_dir)
    spconfig_file = posixpath.join(remote_home_dir, ".spconfig")

    returncode = run_remote_cmd(args=args, remote_cmd="test -e " + shlex.quote(spconfig_file), check=False).returncode
    assert returncode in [0, 1]
    write_spconfig = True
    if returncode == 0:
        run_remote_cmd(args=args, remote_cmd="test -f " + shlex.quote(spconfig_file) + " && test ! -L " + shlex.quote(spconfig_file))
        spconfig_str = run_remote_cmd(args=args, remote_cmd="cat " + shlex.quote(spconfig_file), stdout=subprocess.PIPE, text=True).stdout
        if spconfig_str == saved["spconfig"]:
            spear.log(f"{spconfig_file} already matches the saved copy.")
            write_spconfig = False
        else:
            _rename_remote_path(args=args, path=spconfig_file)
    if write_spconfig:
        run_remote_cmd(args=args, remote_cmd="cat > " + shlex.quote(spconfig_file), input=saved["spconfig"].encode())

    for symlink in get_remote_spconfig(spconfig_str=saved["spconfig"]).SP_CONFIG.SYMLINKS:
        physical_path = shlex.quote(symlink["PHYSICAL_PATH"])
        virtual_path = shlex.quote(symlink["VIRTUAL_PATH"])
        returncode = run_remote_cmd(args=args, remote_cmd=f"test -L {virtual_path} && test \"$(readlink -- {virtual_path})\" = {physical_path}", check=False).returncode
        assert returncode in [0, 1]
        if returncode == 0:
            continue
        run_remote_cmd(args=args, remote_cmd="test -e " + physical_path)
        returncode = run_remote_cmd(args=args, remote_cmd=f"test -e {virtual_path} || test -L {virtual_path}", check=False).returncode
        assert returncode in [0, 1]
        if returncode == 0:
            _rename_remote_path(args=args, path=symlink["VIRTUAL_PATH"])
        run_remote_cmd(args=args, remote_cmd=f"mkdir -p -- {shlex.quote(posixpath.dirname(symlink['VIRTUAL_PATH']))} && ln -s -- {physical_path} {virtual_path}")

    check_remote_spconfig(args=args, data_mount_points=data_mount_points, server_type=server_type)

    spear.log("Finished restoring ~/.spconfig and its symlinks.")

# The new AMI's volumes start out small, and we enlarged them before the new instance's second boot. cloud-init grows
# the partitions (and the root filesystem) on every boot, but it only grows other filesystems (e.g., /tmp) on the first
# boot, so we grow any filesystem that is still much smaller than its partition.
def _grow_remote_filesystems(args, saved, new_instance):
    spear.log("Checking filesystem sizes on volumes provided by the new AMI...")

    lsblk_str = run_remote_cmd(args=args, remote_cmd="lsblk -J -b -o NAME,PATH,SERIAL,SIZE,TYPE,FSTYPE,MOUNTPOINTS", stdout=subprocess.PIPE, text=True).stdout
    block_devices_by_serial = get_block_devices_by_serial(lsblk_str=lsblk_str)

    summary = []
    for mapping in new_instance["BlockDeviceMappings"]:
        volume_id = mapping["Ebs"]["VolumeId"]
        if volume_id in saved["data_volume_ids"]:
            continue
        assert volume_id.replace("-", "") in block_devices_by_serial
        disk = block_devices_by_serial[volume_id.replace("-", "")]
        filesystem_device = max(disk.get("children", [disk]), key=lambda block_device: int(block_device["size"]))
        mount_points = [ mount_point for mount_point in filesystem_device["mountpoints"] if mount_point is not None ]
        assert filesystem_device["type"] in ["disk", "part"]
        assert filesystem_device["fstype"] in ["ext4", "xfs"]
        assert len(mount_points) > 0
        assert int(filesystem_device["size"]) >= 0.9 * int(disk["size"])

        filesystem_size = _get_remote_filesystem_size(args=args, mount_point=mount_points[0])
        if filesystem_size < 0.9 * int(filesystem_device["size"]):
            if filesystem_device["fstype"] == "ext4":
                run_remote_cmd(args=args, remote_cmd="sudo -n resize2fs " + shlex.quote(filesystem_device["path"]))
            else:
                run_remote_cmd(args=args, remote_cmd="sudo -n xfs_growfs " + shlex.quote(mount_points[0]))
            filesystem_size = _get_remote_filesystem_size(args=args, mount_point=mount_points[0])
            assert filesystem_size >= 0.9 * int(filesystem_device["size"])

        summary.append({
            "VolumeId": volume_id,
            "Device": filesystem_device["path"],
            "FsType": filesystem_device["fstype"],
            "MountPoints": ", ".join(mount_points),
            "PartitionSize": f"{int(filesystem_device['size']) / 2**30:.1f} GiB",
            "FilesystemSize": f"{filesystem_size / 2**30:.1f} GiB"})
    log_table(rows=summary)

    spear.log("Finished checking filesystem sizes on volumes provided by the new AMI.")

def _rename_remote_path(args, path):
    backup_path = shlex.quote(path + ".bak")
    run_remote_cmd(args=args, remote_cmd=f"test ! -e {backup_path} && test ! -L {backup_path} && mv -- {shlex.quote(path)} {backup_path}")

def _update_remote_perforce_stat(args, path, expected_stat):
    quoted_path = shlex.quote(path)
    path_stat = get_remote_stat(args=args, path=path)
    if [path_stat["owner"], path_stat["group"]] != [expected_stat["owner"], expected_stat["group"]]:
        run_remote_cmd(args=args, remote_cmd=f"sudo -n chown {shlex.quote(expected_stat['owner'] + ':' + expected_stat['group'])} {quoted_path}")
    if path_stat["mode"] != expected_stat["mode"]:
        run_remote_cmd(args=args, remote_cmd=f"sudo -n chmod {shlex.quote(expected_stat['mode'])} {quoted_path}")
    path_stat = get_remote_stat(args=args, path=path)
    assert [path_stat["mode"], path_stat["owner"], path_stat["group"]] == [expected_stat["mode"], expected_stat["owner"], expected_stat["group"]]


#
# Private AWS
#

def _check_aws_elastic_ip(aws_session, aws_instance):
    spear.log(f"Checking elastic IP for instance {aws_instance['InstanceId']}...")
    ec2 = aws_session.client("ec2")

    response = call_aws_func(func=ec2.describe_addresses, Filters=[{"Name": "instance-id", "Values": [aws_instance["InstanceId"]]}])
    spear.log(f"Found {len(response['Addresses'])} elastic IPs.")
    assert len(response["Addresses"]) <= 1

    if len(response["Addresses"]) == 1:
        address = response["Addresses"][0]
        spear.log("Elastic IP:")
        log_dict(d={"PublicIp": address["PublicIp"], "AllocationId": address.get("AllocationId"), "AssociationId": address.get("AssociationId")})
        assert address.get("InstanceId") == aws_instance["InstanceId"]
        assert address["PublicIp"] == aws_instance.get("PublicIpAddress")
    else:
        spear.log("Instance has no elastic IP, so its public IP address will change when the instance is replaced.")
        address = None

    spear.log(f"Finished checking elastic IP for instance {aws_instance['InstanceId']}.")

    return address

def _check_aws_volumes(aws_session, aws_instance):
    spear.log("Checking EBS volumes...")
    ec2 = aws_session.client("ec2")

    # An attached EBS volume is NOT moved to the new instance if (1) its device name is in the current AMI's block
    # device mappings, because then the AMI provides it (e.g., the root volume, or a scratch volume for /tmp), and
    # the new AMI will provide a fresh one; or (2) it is marked DeleteOnTermination, because then it is meant to be
    # disposable. Every other attached EBS volume is a data volume that will be moved to the new instance.
    response = call_aws_func(func=ec2.describe_images, ImageIds=[aws_instance["ImageId"]])
    assert len(response["Images"]) == 1 # fails if the current AMI has been deregistered
    ami_device_names = [ mapping["DeviceName"] for mapping in response["Images"][0]["BlockDeviceMappings"] ]
    spear.log(f"Devices provided by current AMI {aws_instance['ImageId']}: ", ami_device_names)
    assert aws_instance["RootDeviceName"] in ami_device_names

    availability_zone = aws_instance["Placement"]["AvailabilityZone"]
    block_device_mappings = { mapping["Ebs"]["VolumeId"]: mapping for mapping in aws_instance["BlockDeviceMappings"] }
    response = call_aws_func(func=ec2.describe_volumes, VolumeIds=sorted(block_device_mappings.keys()))
    volumes = { volume["VolumeId"]: volume for volume in response["Volumes"] }
    assert set(volumes.keys()) == set(block_device_mappings.keys())

    data_volume_ids = []
    other_volume_ids = []
    not_moved_reasons = {}
    for volume_id in sorted(volumes.keys(), key=lambda volume_id: block_device_mappings[volume_id]["DeviceName"]):
        volume = volumes[volume_id]
        mapping = block_device_mappings[volume_id]
        provided_by_ami = mapping["DeviceName"] in ami_device_names
        delete_on_termination = mapping["Ebs"]["DeleteOnTermination"]
        assert mapping["Ebs"]["Status"] == "attached"

        if provided_by_ami:
            other_volume_ids.append(volume_id)
            not_moved_reasons[volume_id] = "provided by AMI"
            if not delete_on_termination:
                spear.log(
                    f"Note: Volume {volume_id} ({mapping['DeviceName']}) is provided by the AMI, but DeleteOnTermination is False, ",
                    "so it will remain after the old instance is terminated.")
        elif delete_on_termination:
            other_volume_ids.append(volume_id)
            not_moved_reasons[volume_id] = "DeleteOnTermination"
            spear.log(
                f"WARNING: Volume {volume_id} ({mapping['DeviceName']}) isn't provided by the AMI, but it is marked DeleteOnTermination, ",
                "so it will NOT be moved to the new instance. ",
                "If it contains data you want to keep, set DeleteOnTermination to False and run this script again.")
        else:
            data_volume_ids.append(volume_id)
            assert volume["AvailabilityZone"] == availability_zone
            assert not volume["MultiAttachEnabled"]

    assert len(data_volume_ids) > 0

    response = call_aws_func(func=ec2.describe_snapshots, OwnerIds=["self"], Filters=[{"Name": "volume-id", "Values": data_volume_ids}])
    snapshots = sorted(response["Snapshots"], key=lambda snapshot: snapshot["StartTime"])
    latest_snapshots = []
    for volume_id in data_volume_ids:
        volume_snapshots = [ snapshot for snapshot in snapshots if snapshot["VolumeId"] == volume_id ]
        if len(volume_snapshots) == 0:
            latest_snapshots.append({"VolumeId": volume_id, "SnapshotId": None, "State": None, "StartTime": None})
        else:
            snapshot = volume_snapshots[-1]
            latest_snapshots.append({"VolumeId": volume_id, "SnapshotId": snapshot["SnapshotId"], "State": snapshot["State"], "StartTime": snapshot["StartTime"].strftime("%Y-%m-%d %H:%M:%S %Z")})
    spear.log(f"Found {len(snapshots)} existing snapshots of data volumes. Most recent snapshot of each data volume:")
    log_table(rows=latest_snapshots)

    spear.log("Finished checking EBS volumes.")

    return {
        "data_volume_ids": data_volume_ids,
        "other_volume_ids": other_volume_ids,
        "not_moved_reasons": not_moved_reasons,
        "block_device_mappings": block_device_mappings,
        "snapshots": snapshots,
        "volumes": [ volumes[volume_id] for volume_id in sorted(volumes.keys()) ]}

def _check_aws_new_ami(args, aws_session, aws_instance, volumes):
    spear.log(f"Checking new AMI {args.aws_ami_id}...")
    ec2 = aws_session.client("ec2")

    assert args.aws_ami_id.startswith("ami-")
    response = call_aws_func(func=ec2.describe_images, ImageIds=[args.aws_ami_id])
    assert len(response["Images"]) == 1
    image = response["Images"][0]

    spear.log("New AMI:")
    log_dict(d={
        "Name": image.get("Name"),
        "Description": image.get("Description"),
        "CreationDate": image.get("CreationDate"),
        "OwnerId": image.get("OwnerId"),
        "State": image["State"],
        "Architecture": image["Architecture"],
        "PlatformDetails": image["PlatformDetails"]})
    spear.log("New AMI block device mappings:")
    pprint.pprint(image["BlockDeviceMappings"], sort_dicts=False)
    assert image["State"] == "available"
    assert image["Architecture"] == aws_instance["Architecture"]
    assert image["PlatformDetails"] == aws_instance["PlatformDetails"]

    # The new AMI must provide a volume for each device name that isn't moved (so we can match its size and
    # performance), and it must not use any data volume's device name (so we can attach the data volumes with the
    # same device names).
    new_ami_device_names = [ mapping["DeviceName"] for mapping in image["BlockDeviceMappings"] ]
    assert image["RootDeviceName"] == aws_instance["RootDeviceName"]
    for volume_id in volumes["other_volume_ids"]:
        assert volumes["block_device_mappings"][volume_id]["DeviceName"] in new_ami_device_names
    for volume_id in volumes["data_volume_ids"]:
        assert volumes["block_device_mappings"][volume_id]["DeviceName"] not in new_ami_device_names

    spear.log(f"Finished checking new AMI {args.aws_ami_id}.")

# Returns a dict that maps each data volume ID to the ID of the instance that it is attached to, or to None if it is
# available. Each data volume must be attached to the old instance or the new instance with its original device name,
# or available.
def _check_aws_data_volumes(aws_session, saved, old_instance, new_instance):
    spear.log("Checking where data volumes are attached...")
    ec2 = aws_session.client("ec2")

    device_names = { mapping["Ebs"]["VolumeId"]: mapping["DeviceName"] for mapping in saved["aws_instance"]["BlockDeviceMappings"] }
    allowed_instance_ids = [old_instance["InstanceId"]]
    if new_instance is not None:
        allowed_instance_ids.append(new_instance["InstanceId"])

    response = call_aws_func(func=ec2.describe_volumes, VolumeIds=saved["data_volume_ids"])
    volumes = { volume["VolumeId"]: volume for volume in response["Volumes"] }
    assert set(volumes.keys()) == set(saved["data_volume_ids"])

    data_volume_instance_ids = {}
    summary = []
    for volume_id in saved["data_volume_ids"]:
        volume = volumes[volume_id]
        if len(volume["Attachments"]) == 0:
            assert volume["State"] == "available"
            data_volume_instance_ids[volume_id] = None
        else:
            assert len(volume["Attachments"]) == 1
            attachment = volume["Attachments"][0]
            assert attachment["State"] == "attached"
            assert attachment["Device"] == device_names[volume_id]
            assert attachment["InstanceId"] in allowed_instance_ids
            data_volume_instance_ids[volume_id] = attachment["InstanceId"]
        summary.append({"VolumeId": volume_id, "DeviceName": device_names[volume_id], "State": volume["State"], "InstanceId": data_volume_instance_ids[volume_id]})
    log_table(rows=summary)

    spear.log("Finished checking where data volumes are attached.")

    return data_volume_instance_ids

def _get_aws_instance_desc(args, aws_session):
    spear.log(f"Getting instance '{args.aws_instance_name}'...")
    ec2 = aws_session.client("ec2")

    aws_instance = _get_aws_instance(aws_session=aws_session, aws_instance_name=args.aws_instance_name)

    aws_instance_attributes = {}
    for attribute, key in [("disableApiTermination", "DisableApiTermination"), ("disableApiStop", "DisableApiStop")]:
        response = call_aws_func(func=ec2.describe_instance_attribute, InstanceId=aws_instance["InstanceId"], Attribute=attribute)
        aws_instance_attributes[key] = response[key]["Value"]

    spear.log("Instance:")
    log_dict(d={
        "InstanceId": aws_instance["InstanceId"],
        "State": aws_instance["State"]["Name"],
        "InstanceType": aws_instance["InstanceType"],
        "ImageId": aws_instance["ImageId"],
        "PlatformDetails": aws_instance["PlatformDetails"],
        "AvailabilityZone": aws_instance["Placement"]["AvailabilityZone"],
        "PublicIpAddress": aws_instance.get("PublicIpAddress"),
        "SecurityGroups": get_aws_security_group_strs(aws_instance=aws_instance),
        **aws_instance_attributes})

    # EC2 only sets Platform for Windows instances, and every remote command assumes that the instance runs Linux.
    assert "Platform" not in aws_instance

    spear.log(f"Finished getting instance '{args.aws_instance_name}'.")

    return {"aws_instance": aws_instance, "aws_instance_attributes": aws_instance_attributes}

def _get_aws_instance(aws_session, aws_instance_name):
    ec2 = aws_session.client("ec2")
    # Name tags aren't guaranteed to be unique, so we look at instances in every state except terminated, and we
    # require exactly one match. Terminated instances remain visible for a while after termination, but they can't
    # be the instance we want. We also look for instances named <aws-instance-name>-new, because we refuse to continue
    # while an update is in progress (see get_aws_new_instance_name(...)).
    new_instance_name = get_aws_new_instance_name(aws_instance_name=aws_instance_name)
    filters = [
        {"Name": "tag:Name", "Values": [aws_instance_name, new_instance_name]},
        {"Name": "instance-state-name", "Values": ["pending", "running", "shutting-down", "stopping", "stopped"]}]
    response = call_aws_func(func=ec2.describe_instances, Filters=filters)
    instances = [ aws_instance for reservation in response["Reservations"] for aws_instance in reservation["Instances"] ]
    names = [ get_aws_tag(resource=aws_instance, key="Name") for aws_instance in instances ]
    spear.log(f"Found {len(instances)} instances: ", [ f"{aws_instance['InstanceId']} ({name})" for aws_instance, name in zip(instances, names) ])
    if names != [aws_instance_name]:
        spear.log(
            f"Expected exactly one instance named '{aws_instance_name}' and none named '{new_instance_name}'. ",
            f"An update of '{aws_instance_name}' might be in progress. Finish or abandon it and try again. ",
            "See spear.server.get_aws_new_instance_name(...) for details.")
    assert names == [aws_instance_name]
    aws_instance = instances[0]

    assert aws_instance["State"]["Name"] == "running"
    assert "PublicIpAddress" in aws_instance # we need it for SSH

    return aws_instance

def _get_aws_instance_by_id(aws_session, instance_id):
    ec2 = aws_session.client("ec2")
    response = call_aws_func(func=ec2.describe_instances, InstanceIds=[instance_id])
    instances = [ aws_instance for reservation in response["Reservations"] for aws_instance in reservation["Instances"] ]
    assert len(instances) == 1
    return instances[0]

def _get_aws_client_token(saved):
    return f"server-update-{saved['aws_instance']['InstanceId']}-{saved['update_id']}"

def _get_aws_volume_config(volume):
    config = {"Size": volume["Size"], "VolumeType": volume["VolumeType"]}
    if volume["VolumeType"] in ["gp3", "io1", "io2"]:
        config["Iops"] = volume["Iops"]
    if volume["VolumeType"] == "gp3":
        config["Throughput"] = volume["Throughput"]
    return config

def _launch_aws_new_instance(args, aws_session, saved, old_instance):
    spear.log("Launching new instance...")
    ec2 = aws_session.client("ec2")
    new_instance_name = get_aws_new_instance_name(aws_instance_name=args.aws_instance_name)
    client_token = _get_aws_client_token(saved=saved)

    # We don't copy the old instance's PrivateDnsNameOptions, so the new instance gets the subnet's defaults. They
    # control which private DNS names resolve to the instance within the VPC, and these names include the instance ID
    # or the private IP address, which change anyway.
    call_aws_func(
        func=ec2.run_instances,
        ImageId=args.aws_ami_id,
        InstanceType=_launch_instance_type,
        MinCount=1,
        MaxCount=1,
        KeyName=old_instance["KeyName"],
        SubnetId=old_instance["SubnetId"],
        SecurityGroupIds=[ security_group["GroupId"] for security_group in old_instance["SecurityGroups"] ],
        TagSpecifications=[{"ResourceType": "instance", "Tags": [{"Key": "Name", "Value": new_instance_name}]}],
        ClientToken=client_token)

    # EC2 is eventually consistent, so the new instance might not be visible right after we launch it.
    wait_for_aws(aws_session=aws_session, waiter_name="instance_exists", Filters=[{"Name": "client-token", "Values": [client_token]}])

    spear.log("Finished launching new instance.")

# We let the new instance finish its first boot before stopping it, so cloud-init's per-instance setup isn't
# interrupted.
def _stop_aws_new_instance_after_first_boot(aws_session, new_instance):
    spear.log("Stopping new instance after its first boot...")
    ec2 = aws_session.client("ec2")
    instance_id = new_instance["InstanceId"]
    state = new_instance["State"]["Name"]
    if state in ["pending", "running"]:
        wait_for_aws(aws_session=aws_session, waiter_name="instance_running", InstanceIds=[instance_id])
        wait_for_aws(aws_session=aws_session, waiter_name="instance_status_ok", InstanceIds=[instance_id])
        call_aws_func(func=ec2.stop_instances, InstanceIds=[instance_id])
    wait_for_aws(aws_session=aws_session, waiter_name="instance_stopped", InstanceIds=[instance_id])
    spear.log("Finished stopping new instance after its first boot.")

def _update_aws_new_instance_type(aws_session, old_instance, new_instance_id):
    spear.log("Updating new instance type...")
    ec2 = aws_session.client("ec2")
    new_instance = _get_aws_instance_by_id(aws_session=aws_session, instance_id=new_instance_id)

    if new_instance["InstanceType"] != old_instance["InstanceType"]:
        assert new_instance["State"]["Name"] == "stopped"
        call_aws_func(func=ec2.modify_instance_attribute, InstanceId=new_instance_id, InstanceType={"Value": old_instance["InstanceType"]})
        new_instance = wait_for_aws_instance(aws_session=aws_session, instance_id=new_instance_id, condition_func=lambda aws_instance: aws_instance["InstanceType"] == old_instance["InstanceType"])

    if new_instance["EbsOptimized"] != old_instance["EbsOptimized"]:
        assert new_instance["State"]["Name"] == "stopped"
        call_aws_func(func=ec2.modify_instance_attribute, InstanceId=new_instance_id, EbsOptimized={"Value": old_instance["EbsOptimized"]})
        new_instance = wait_for_aws_instance(aws_session=aws_session, instance_id=new_instance_id, condition_func=lambda aws_instance: aws_instance["EbsOptimized"] == old_instance["EbsOptimized"])

    spear.log(f"New instance type: {new_instance['InstanceType']} (EbsOptimized: {new_instance['EbsOptimized']})")

    spear.log("Finished updating new instance type.")

# Each volume provided by the new AMI gets the size, type, IOPS, and throughput of the old instance's volume with the
# same device name. AWS only allows one modification per volume every 6 hours, so we only modify a volume if it
# doesn't match already.
def _update_aws_new_instance_volumes(aws_session, saved, new_instance_id):
    spear.log("Updating volumes provided by the new AMI...")
    ec2 = aws_session.client("ec2")
    new_instance = _get_aws_instance_by_id(aws_session=aws_session, instance_id=new_instance_id)

    old_device_names = { mapping["Ebs"]["VolumeId"]: mapping["DeviceName"] for mapping in saved["aws_instance"]["BlockDeviceMappings"] }
    old_volumes = { volume["VolumeId"]: volume for volume in saved["volumes"] }
    new_mappings = { mapping["DeviceName"]: mapping for mapping in new_instance["BlockDeviceMappings"] }

    summary = []
    for old_volume_id in saved["other_volume_ids"]:
        device_name = old_device_names[old_volume_id]
        assert device_name in new_mappings
        new_volume_id = new_mappings[device_name]["Ebs"]["VolumeId"]
        target = _get_aws_volume_config(volume=old_volumes[old_volume_id])

        _wait_for_aws_volume_modification(aws_session=aws_session, volume_id=new_volume_id, modification_requested=False)
        response = call_aws_func(func=ec2.describe_volumes, VolumeIds=[new_volume_id])
        new_volume = response["Volumes"][0]
        assert new_volume["Size"] <= target["Size"] # volumes can't shrink
        if _get_aws_volume_config(volume=new_volume) != target:
            call_aws_func(func=ec2.modify_volume, VolumeId=new_volume_id, **target)
            _wait_for_aws_volume_modification(aws_session=aws_session, volume_id=new_volume_id, modification_requested=True)
            response = call_aws_func(func=ec2.describe_volumes, VolumeIds=[new_volume_id])
            new_volume = response["Volumes"][0]
            assert _get_aws_volume_config(volume=new_volume) == target

        # We copy every tag, including Name, so the new volume's snapshots are named the same as the old volume's.
        tags = [ tag for tag in old_volumes[old_volume_id].get("Tags", []) if not tag["Key"].startswith("aws:") ]
        missing_tags = [ tag for tag in tags if get_aws_tag(resource=new_volume, key=tag["Key"]) != tag["Value"] ]
        if len(missing_tags) > 0:
            call_aws_func(func=ec2.create_tags, Resources=[new_volume_id], Tags=missing_tags)

        if not new_mappings[device_name]["Ebs"]["DeleteOnTermination"]:
            call_aws_func(func=ec2.modify_instance_attribute, InstanceId=new_instance_id, BlockDeviceMappings=[{"DeviceName": device_name, "Ebs": {"DeleteOnTermination": True}}])
            wait_for_aws_instance(aws_session=aws_session, instance_id=new_instance_id, condition_func=lambda aws_instance: [ mapping["Ebs"]["DeleteOnTermination"] for mapping in aws_instance["BlockDeviceMappings"] if mapping["DeviceName"] == device_name ] == [True])

        summary.append({"DeviceName": device_name, "OldVolumeId": old_volume_id, "NewVolumeId": new_volume_id, **target})

    log_table(rows=summary)

    new_instance = _get_aws_instance_by_id(aws_session=aws_session, instance_id=new_instance_id)
    for mapping in new_instance["BlockDeviceMappings"]:
        if mapping["Ebs"]["VolumeId"] not in saved["data_volume_ids"]:
            assert mapping["Ebs"]["DeleteOnTermination"]

    spear.log("Finished updating volumes provided by the new AMI.")

def _update_aws_new_instance_options(aws_session, old_instance, new_instance_id):
    spear.log("Updating new instance metadata options, IAM instance profile, and tags...")
    ec2 = aws_session.client("ec2")
    new_instance = _get_aws_instance_by_id(aws_session=aws_session, instance_id=new_instance_id)

    metadata_option_keys = ["HttpTokens", "HttpPutResponseHopLimit", "HttpEndpoint", "HttpProtocolIpv6", "InstanceMetadataTags"]
    metadata_options = { key: old_instance["MetadataOptions"][key] for key in metadata_option_keys }
    if { key: new_instance["MetadataOptions"][key] for key in metadata_option_keys } != metadata_options:
        call_aws_func(func=ec2.modify_instance_metadata_options, InstanceId=new_instance_id, **metadata_options)

    if "IamInstanceProfile" in old_instance:
        response = call_aws_func(func=ec2.describe_iam_instance_profile_associations, Filters=[{"Name": "instance-id", "Values": [new_instance_id]}])
        associations = [ association for association in response["IamInstanceProfileAssociations"] if association["State"] in ["associating", "associated"] ]
        if len(associations) == 0:
            call_aws_func(func=ec2.associate_iam_instance_profile, InstanceId=new_instance_id, IamInstanceProfile={"Arn": old_instance["IamInstanceProfile"]["Arn"]})
        else:
            assert len(associations) == 1
            assert associations[0]["IamInstanceProfile"]["Arn"] == old_instance["IamInstanceProfile"]["Arn"]

    # We copy every tag except Name, which we set separately, and tags with the reserved aws: prefix.
    tags = [ tag for tag in old_instance.get("Tags", []) if tag["Key"] != "Name" and not tag["Key"].startswith("aws:") ]
    missing_tags = [ tag for tag in tags if get_aws_tag(resource=new_instance, key=tag["Key"]) != tag["Value"] ]
    if len(missing_tags) > 0:
        call_aws_func(func=ec2.create_tags, Resources=[new_instance_id], Tags=missing_tags)

    spear.log("Finished updating new instance metadata options, IAM instance profile, and tags.")

def _stop_aws_old_instance(aws_session, old_instance_id):
    spear.log("Stopping old instance...")
    ec2 = aws_session.client("ec2")
    old_instance = _get_aws_instance_by_id(aws_session=aws_session, instance_id=old_instance_id)
    if old_instance["State"]["Name"] in ["pending", "running"]:
        call_aws_func(func=ec2.stop_instances, InstanceIds=[old_instance_id])
    wait_for_aws(aws_session=aws_session, waiter_name="instance_stopped", InstanceIds=[old_instance_id])
    spear.log("Finished stopping old instance.")

# We snapshot each data volume after the old instance is stopped, so each snapshot is consistent, and we wait for each
# snapshot to complete before detaching its volume.
def _create_aws_snapshots(args, aws_session, saved, old_instance_id, new_instance_id, data_volume_instance_ids):
    spear.log("Creating snapshots of data volumes...")
    ec2 = aws_session.client("ec2")

    description = get_aws_snapshot_description(args=args, old_instance_id=old_instance_id, update_id=saved["update_id"])
    volumes = { volume["VolumeId"]: volume for volume in saved["volumes"] }
    snapshot_ids = []
    summary = []
    for volume_id, instance_id in data_volume_instance_ids.items():
        filters = [{"Name": "volume-id", "Values": [volume_id]}, {"Name": "description", "Values": [description]}]
        response = call_aws_func(func=ec2.describe_snapshots, OwnerIds=["self"], Filters=filters)
        snapshots = [ snapshot for snapshot in response["Snapshots"] if snapshot["State"] in ["pending", "completed"] ]
        assert len(snapshots) <= 1
        if len(snapshots) == 0:
            # We always snapshot a data volume before attaching it to the new instance.
            assert instance_id != new_instance_id
            # We name each snapshot after its volume, or after its volume ID if the volume isn't named.
            volume_name = get_aws_tag(resource=volumes[volume_id], key="Name")
            snapshot_name = f"{volume_id if volume_name is None else volume_name}-snapshot-{saved['update_id']}"
            snapshot = call_aws_func(
                func=ec2.create_snapshot,
                VolumeId=volume_id,
                Description=description,
                TagSpecifications=[{"ResourceType": "snapshot", "Tags": [{"Key": "Name", "Value": snapshot_name}]}])
        else:
            snapshot = snapshots[0]
        snapshot_ids.append(snapshot["SnapshotId"])
        summary.append({"VolumeId": volume_id, "SnapshotId": snapshot["SnapshotId"], "Name": get_aws_tag(resource=snapshot, key="Name"), "Description": description})
    log_table(rows=summary)

    _wait_for_aws_snapshots_to_exist(aws_session=aws_session, snapshot_ids=snapshot_ids)
    wait_for_aws(aws_session=aws_session, waiter_name="snapshot_completed", SnapshotIds=snapshot_ids, OwnerIds=["self"], WaiterConfig={"Delay": 30, "MaxAttempts": 960})

    spear.log("Finished creating snapshots of data volumes.")

def _detach_aws_data_volumes(aws_session, old_instance_id, data_volume_instance_ids):
    spear.log("Detaching data volumes from old instance...")
    ec2 = aws_session.client("ec2")
    volume_ids = [ volume_id for volume_id, instance_id in data_volume_instance_ids.items() if instance_id == old_instance_id ]
    if len(volume_ids) > 0:
        assert _get_aws_instance_by_id(aws_session=aws_session, instance_id=old_instance_id)["State"]["Name"] == "stopped"
        for volume_id in volume_ids:
            call_aws_func(func=ec2.detach_volume, VolumeId=volume_id, InstanceId=old_instance_id)
        wait_for_aws(aws_session=aws_session, waiter_name="volume_available", VolumeIds=volume_ids)
    else:
        spear.log("No data volumes are attached to the old instance.")
    spear.log("Finished detaching data volumes from old instance.")

def _attach_aws_data_volumes(aws_session, saved, new_instance_id):
    spear.log("Attaching data volumes to new instance...")
    ec2 = aws_session.client("ec2")
    device_names = { mapping["Ebs"]["VolumeId"]: mapping["DeviceName"] for mapping in saved["aws_instance"]["BlockDeviceMappings"] }
    response = call_aws_func(func=ec2.describe_volumes, VolumeIds=saved["data_volume_ids"])
    volume_ids = [ volume["VolumeId"] for volume in response["Volumes"] if volume["State"] == "available" ]
    if len(volume_ids) > 0:
        assert _get_aws_instance_by_id(aws_session=aws_session, instance_id=new_instance_id)["State"]["Name"] == "stopped"
        for volume_id in volume_ids:
            call_aws_func(func=ec2.attach_volume, VolumeId=volume_id, InstanceId=new_instance_id, Device=device_names[volume_id])
        wait_for_aws(aws_session=aws_session, waiter_name="volume_in_use", VolumeIds=volume_ids)

        # A volume is in-use as soon as it starts attaching, so we also wait for each attachment to finish.
        spear.log(f"Waiting for data volumes to finish attaching (up to {_poll_attempts * _poll_delay_seconds / 60:.0f} minutes)...")
        attached = False
        for attempt in range(_poll_attempts):
            response = call_aws_func(func=ec2.describe_volumes, VolumeIds=volume_ids)
            if all([ [ attachment["State"] for attachment in volume["Attachments"] ] == ["attached"] for volume in response["Volumes"] ]):
                attached = True
                break
            time.sleep(_poll_delay_seconds)
        if not attached:
            spear.log(
                "Timed out waiting for data volumes to finish attaching. ",
                "In the EC2 console, check the state of the data volumes under Elastic Block Store > Volumes, ",
                "and try again once they are attached to the new instance.")
            assert False
        spear.log("Finished waiting for data volumes to finish attaching.")
    else:
        spear.log("No data volumes are available to attach.")

    spear.log("Finished attaching data volumes to new instance.")

def _start_aws_new_instance(aws_session, new_instance_id):
    spear.log("Starting new instance...")
    ec2 = aws_session.client("ec2")
    new_instance = _get_aws_instance_by_id(aws_session=aws_session, instance_id=new_instance_id)
    if new_instance["State"]["Name"] in ["stopping", "stopped"]:
        wait_for_aws(aws_session=aws_session, waiter_name="instance_stopped", InstanceIds=[new_instance_id])
        call_aws_func(func=ec2.start_instances, InstanceIds=[new_instance_id])
    wait_for_aws(aws_session=aws_session, waiter_name="instance_running", InstanceIds=[new_instance_id])
    wait_for_aws(aws_session=aws_session, waiter_name="instance_status_ok", InstanceIds=[new_instance_id])
    spear.log("Finished starting new instance.")

def _associate_aws_elastic_ip(aws_session, saved, new_instance_id):
    spear.log("Moving elastic IP to new instance...")
    ec2 = aws_session.client("ec2")

    if saved["elastic_ip"] is not None:
        allocation_id = saved["elastic_ip"]["AllocationId"]
        response = call_aws_func(func=ec2.describe_addresses, AllocationIds=[allocation_id])
        assert len(response["Addresses"]) == 1
        if response["Addresses"][0].get("InstanceId") != new_instance_id:
            call_aws_func(func=ec2.associate_address, AllocationId=allocation_id, InstanceId=new_instance_id, AllowReassociation=True)
        wait_for_aws_instance(aws_session=aws_session, instance_id=new_instance_id, condition_func=lambda aws_instance: aws_instance.get("PublicIpAddress") == saved["elastic_ip"]["PublicIp"])
    else:
        spear.log("The old instance doesn't have an elastic IP.")

    spear.log("Finished moving elastic IP to new instance.")

# By convention, everything important lives on data volumes, so once the old instance is no longer needed, its
# remaining volumes can be deleted along with it.
def _update_aws_old_instance_volumes(aws_session, saved, old_instance_id):
    spear.log("Setting DeleteOnTermination on the old instance's remaining volumes...")
    ec2 = aws_session.client("ec2")
    old_instance = _get_aws_instance_by_id(aws_session=aws_session, instance_id=old_instance_id)
    for mapping in old_instance["BlockDeviceMappings"]:
        assert mapping["Ebs"]["VolumeId"] not in saved["data_volume_ids"]
        if not mapping["Ebs"]["DeleteOnTermination"]:
            call_aws_func(func=ec2.modify_instance_attribute, InstanceId=old_instance_id, BlockDeviceMappings=[{"DeviceName": mapping["DeviceName"], "Ebs": {"DeleteOnTermination": True}}])
    wait_for_aws_instance(aws_session=aws_session, instance_id=old_instance_id, condition_func=lambda aws_instance: all([ mapping["Ebs"]["DeleteOnTermination"] for mapping in aws_instance["BlockDeviceMappings"] ]))
    spear.log("Finished setting DeleteOnTermination on the old instance's remaining volumes.")

# We only keep one previous instance, so we rename the instance that was renamed to <aws-instance-name>-old by the
# previous update to <aws-instance-name>-terminated, and then we terminate it. We also look for instances named
# <aws-instance-name>-terminated, in case an earlier run renamed one but failed before terminating it. If this script
# is run again after the old instance was renamed to <aws-instance-name>-old, we skip the old instance. We require that
# the previous instance is stopped and that every volume attached to it is marked DeleteOnTermination, which is always
# the case after this script has finished. If this fails, the instance wasn't set up by this script, so check it and
# terminate it manually.
def _terminate_aws_previous_old_instance(args, aws_session, saved):
    spear.log("Looking for previous old instance...")
    
    ec2 = aws_session.client("ec2")

    old_instance_name = get_aws_old_instance_name(aws_instance_name=args.aws_instance_name)
    terminated_instance_name = get_aws_terminated_instance_name(aws_instance_name=args.aws_instance_name)

    filters = [
        {"Name": "tag:Name", "Values": [old_instance_name, terminated_instance_name]},
        {"Name": "instance-state-name", "Values": ["pending", "running", "shutting-down", "stopping", "stopped"]}]
    response = call_aws_func(func=ec2.describe_instances, Filters=filters)
    instances = [ aws_instance for reservation in response["Reservations"] for aws_instance in reservation["Instances"] if aws_instance["InstanceId"] != saved["aws_instance"]["InstanceId"] ]
    assert len(instances) <= 1
    if len(instances) == 1:
        previous_instance = instances[0]
        previous_instance_id = previous_instance["InstanceId"]
        volume_ids = [ mapping["Ebs"]["VolumeId"] for mapping in previous_instance["BlockDeviceMappings"] ]
        spear.log("Previous old instance:")
        log_dict(d={
            "InstanceId": previous_instance_id,
            "Name": get_aws_tag(resource=previous_instance, key="Name"),
            "State": previous_instance["State"]["Name"],
            "LaunchTime": previous_instance["LaunchTime"],
            "VolumeIds": volume_ids})

        if previous_instance["State"]["Name"] != "shutting-down":
            assert previous_instance["State"]["Name"] == "stopped"
            for mapping in previous_instance["BlockDeviceMappings"]:
                assert mapping["Ebs"]["VolumeId"] not in saved["data_volume_ids"]
                assert mapping["Ebs"]["DeleteOnTermination"]
            if get_aws_tag(resource=previous_instance, key="Name") != terminated_instance_name:
                spear.log(f"Renaming previous old instance to '{terminated_instance_name}'.")
                call_aws_func(func=ec2.create_tags, Resources=[previous_instance_id], Tags=[{"Key": "Name", "Value": terminated_instance_name}])
            response = call_aws_func(func=ec2.describe_instance_attribute, InstanceId=previous_instance_id, Attribute="disableApiTermination")
            if response["DisableApiTermination"]["Value"]:
                call_aws_func(func=ec2.modify_instance_attribute, InstanceId=previous_instance_id, DisableApiTermination={"Value": False})
            call_aws_func(func=ec2.terminate_instances, InstanceIds=[previous_instance_id])
        wait_for_aws(aws_session=aws_session, waiter_name="instance_terminated", InstanceIds=[previous_instance_id])

        # Volumes are deleted shortly after their instance is terminated.
        spear.log(f"Waiting for the previous old instance's volumes to be deleted (up to {_poll_attempts * _poll_delay_seconds / 60:.0f} minutes)...")
        deleted = False
        for attempt in range(_poll_attempts):
            response = call_aws_func(func=ec2.describe_volumes, Filters=[{"Name": "volume-id", "Values": volume_ids}])
            if all([ volume["State"] in ["deleting", "deleted"] for volume in response["Volumes"] ]):
                deleted = True
                break
            time.sleep(_poll_delay_seconds)
        if not deleted:
            spear.log(
                "Timed out waiting for the previous old instance's volumes to be deleted. ",
                "In the EC2 console, check the state of the volumes listed above under Elastic Block Store > Volumes, delete any that are still available, ",
                "and try again.")
            assert False
        spear.log("Finished waiting for the previous old instance's volumes to be deleted.")
    else:
        spear.log("No previous old instance found.")

    spear.log("Finished looking for previous old instance.")

# We keep the snapshots that were taken during this update, and delete the ones that were taken during any earlier
# update (including any abandoned updates).
def _delete_aws_previous_snapshots(args, aws_session, saved, old_instance_id):
    spear.log("Looking for snapshots from previous updates...")
    ec2 = aws_session.client("ec2")

    description = get_aws_snapshot_description(args=args, old_instance_id=old_instance_id, update_id=saved["update_id"])
    description_pattern = get_aws_snapshot_description(args=args, old_instance_id="*", update_id="*")
    response = call_aws_func(func=ec2.describe_snapshots, OwnerIds=["self"], Filters=[{"Name": "description", "Values": [description_pattern]}])
    snapshots = [ snapshot for snapshot in response["Snapshots"] if snapshot["Description"] != description ]
    if len(snapshots) > 0:
        log_table(rows=[ {"SnapshotId": snapshot["SnapshotId"], "VolumeId": snapshot["VolumeId"], "StartTime": snapshot["StartTime"], "Description": snapshot["Description"]} for snapshot in snapshots ])

        # The "*" wildcards in description_pattern match any string, so we check each description more strictly
        # before deleting its snapshot.
        for snapshot in snapshots:
            match = re.fullmatch(r".*\((i-[0-9a-f]+), ([0-9]{8}T[0-9]{6}Z)\)", snapshot["Description"])
            assert match is not None
            assert snapshot["Description"] == get_aws_snapshot_description(args=args, old_instance_id=match.group(1), update_id=match.group(2))
            call_aws_func(func=ec2.delete_snapshot, SnapshotId=snapshot["SnapshotId"])
    else:
        spear.log("No snapshots from previous updates found.")

    spear.log("Finished looking for snapshots from previous updates.")

# We restore these near the end, because DisableApiStop would prevent us from stopping the new instance.
def _update_aws_new_instance_protection(aws_session, saved, new_instance_id):
    spear.log("Restoring termination and stop protection on new instance...")
    ec2 = aws_session.client("ec2")
    for attribute, key in [("disableApiTermination", "DisableApiTermination"), ("disableApiStop", "DisableApiStop")]:
        response = call_aws_func(func=ec2.describe_instance_attribute, InstanceId=new_instance_id, Attribute=attribute)
        if response[key]["Value"] != saved["aws_instance_attributes"][key]:
            call_aws_func(func=ec2.modify_instance_attribute, InstanceId=new_instance_id, **{key: {"Value": saved["aws_instance_attributes"][key]}})
    spear.log("Finished restoring termination and stop protection on new instance.")

def _rename_aws_old_instance(args, aws_session, old_instance_id):
    ec2 = aws_session.client("ec2")
    old_instance_name = get_aws_old_instance_name(aws_instance_name=args.aws_instance_name)
    spear.log(f"Renaming old instance to '{old_instance_name}'...")
    old_instance = _get_aws_instance_by_id(aws_session=aws_session, instance_id=old_instance_id)
    if get_aws_tag(resource=old_instance, key="Name") != old_instance_name:
        call_aws_func(func=ec2.create_tags, Resources=[old_instance_id], Tags=[{"Key": "Name", "Value": old_instance_name}])
    spear.log(f"Finished renaming old instance to '{old_instance_name}'.")

# A modified volume can be used at its new size once the modification is optimizing, which can take hours to
# complete, so we don't wait for completed. EC2 is eventually consistent, so if we just modified the volume
# (modification_requested is True), its modification might not be visible yet, and we also wait until it is.
def _wait_for_aws_volume_modification(aws_session, volume_id, modification_requested):
    spear.log(f"Waiting for any modification of volume {volume_id} to finish (up to {_poll_attempts * _poll_delay_seconds / 60:.0f} minutes)...")
    ec2 = aws_session.client("ec2")
    finished = False
    for attempt in range(_poll_attempts):
        response = call_aws_func(func=ec2.describe_volumes_modifications, Filters=[{"Name": "volume-id", "Values": [volume_id]}])
        modifications = sorted(response["VolumesModifications"], key=lambda modification: modification["StartTime"])
        if len(modifications) > 0:
            assert modifications[-1]["ModificationState"] in ["modifying", "optimizing", "completed"]
            finished = modifications[-1]["ModificationState"] in ["optimizing", "completed"]
        else:
            finished = not modification_requested
        if finished:
            break
        time.sleep(_poll_delay_seconds)
    if not finished:
        spear.log(
            f"Timed out waiting for the modification of volume {volume_id} to finish. ",
            "In the EC2 console, check the volume's state under Elastic Block Store > Volumes, ",
            "and try again once its modification is optimizing or completed.")
        assert False
    spear.log(f"Finished waiting for any modification of volume {volume_id} to finish.")

# EC2 is eventually consistent, so a new snapshot might not be visible right after we create it, and the
# snapshot_completed waiter fails immediately if any of its snapshots aren't visible. So we wait until they are.
def _wait_for_aws_snapshots_to_exist(aws_session, snapshot_ids):
    spear.log(f"Waiting for snapshots to exist (up to {_poll_attempts * _poll_delay_seconds / 60:.0f} minutes)...")
    ec2 = aws_session.client("ec2")
    exist = False
    for attempt in range(_poll_attempts):
        response = call_aws_func(func=ec2.describe_snapshots, OwnerIds=["self"], Filters=[{"Name": "snapshot-id", "Values": snapshot_ids}])
        if set([ snapshot["SnapshotId"] for snapshot in response["Snapshots"] ]) == set(snapshot_ids):
            exist = True
            break
        time.sleep(_poll_delay_seconds)
    if not exist:
        spear.log(
            "Timed out waiting for snapshots to exist. ",
            "In the EC2 console, check whether the snapshots listed above exist under Elastic Block Store > Snapshots, and try again.")
        assert False
    spear.log("Finished waiting for snapshots to exist.")

# We refuse to destroy an instance with a volume that a tools/run_server_<server-type>_create.py script didn't name, so
# we don't destroy an instance that the create script didn't create. Volumes can be unnamed, e.g., if the create script
# was interrupted before naming them.
def _check_aws_instances_to_destroy(args, aws_session, aws_instances):
    spear.log("Checking instances...")
    ec2 = aws_session.client("ec2")

    volume_name_prefix = get_aws_volume_name(args=args, name="")
    for aws_instance in aws_instances:
        volume_ids = [ mapping["Ebs"]["VolumeId"] for mapping in aws_instance["BlockDeviceMappings"] ]
        if len(volume_ids) > 0:
            volumes = call_aws_func(func=ec2.describe_volumes, VolumeIds=volume_ids)["Volumes"]
        else:
            volumes = []
        names = [ get_aws_tag(resource=volume, key="Name") for volume in volumes ]
        spear.log(f"Volumes attached to {aws_instance['InstanceId']}: ", [ f"{volume['VolumeId']} ({name})" for volume, name in zip(volumes, names) ])
        unexpected_names = [ name for name in names if name is not None and not name.startswith(volume_name_prefix) ]
        if len(unexpected_names) > 0:
            spear.log(
                f"Expected every volume attached to {aws_instance['InstanceId']} to be unnamed or named '{volume_name_prefix}*', ",
                "so the instance might not have been created by a run_server_<server-type>_create.py script.")
        assert len(unexpected_names) == 0

    spear.log("Finished checking instances.")

# We find the data mount points the same way that check_aws_instance(...) does, because each symlink in ~/.spconfig
# must point into a data volume.
def _check_aws_instance_server_type(args, aws_session, aws_instance, server_type):
    spear.log(f"Checking server type of instance {aws_instance['InstanceId']}...")

    if aws_instance["State"]["Name"] != "running":
        spear.log(
            f"The instance {aws_instance['InstanceId']} is {aws_instance['State']['Name']}, so we can't check its ~/.spconfig via SSH. ",
            "Start it, and try again.")
    assert aws_instance["State"]["Name"] == "running"

    args.ssh_host = aws_instance["PublicIpAddress"]
    wait_for_remote_ssh(args=args)
    check_remote_system(args=args, aws_instance=aws_instance)
    volumes = _check_aws_volumes(aws_session=aws_session, aws_instance=aws_instance)
    remote_volumes = check_remote_volumes(args=args, data_volume_ids=volumes["data_volume_ids"])
    check_remote_spconfig(args=args, data_mount_points=remote_volumes["data_mount_points"], server_type=server_type)

    spear.log(f"Finished checking server type of instance {aws_instance['InstanceId']}.")

# Returns the instances named <aws-instance-name>, <aws-instance-name>-new, <aws-instance-name>-old, and
# <aws-instance-name>-terminated that haven't been terminated yet.
def _get_aws_instances_to_destroy(args, aws_session):
    spear.log(f"Looking for instances named '{args.aws_instance_name}'...")
    ec2 = aws_session.client("ec2")

    instance_names = [
        args.aws_instance_name,
        get_aws_new_instance_name(aws_instance_name=args.aws_instance_name),
        get_aws_old_instance_name(aws_instance_name=args.aws_instance_name),
        get_aws_terminated_instance_name(aws_instance_name=args.aws_instance_name)]
    filters = [
        {"Name": "tag:Name", "Values": instance_names},
        {"Name": "instance-state-name", "Values": ["pending", "running", "shutting-down", "stopping", "stopped"]}]
    response = call_aws_func(func=ec2.describe_instances, Filters=filters)
    aws_instances = [ aws_instance for reservation in response["Reservations"] for aws_instance in reservation["Instances"] ]
    spear.log(f"Found {len(aws_instances)} instances: ", [ f"{aws_instance['InstanceId']} ({get_aws_tag(resource=aws_instance, key='Name')}, {aws_instance['State']['Name']})" for aws_instance in aws_instances ])

    # Name tags aren't guaranteed to be unique.
    assert len([ aws_instance for aws_instance in aws_instances if get_aws_tag(resource=aws_instance, key="Name") == args.aws_instance_name ]) <= 1

    spear.log(f"Finished looking for instances named '{args.aws_instance_name}'.")

    return aws_instances

# Returns the backup plan, or None if there isn't one. The backup plan must not have any selections other than the one
# named by get_aws_backup_selection_name(...).
def _get_aws_backup_plan_to_destroy(args, aws_session):
    backup = aws_session.client("backup")
    backup_plan_name = get_aws_backup_plan_name(args=args)
    spear.log(f"Looking for backup plan '{backup_plan_name}'...")

    backup_plans = []
    kwargs = {}
    while True:
        response = call_aws_func(func=backup.list_backup_plans, **kwargs)
        backup_plans.extend([ backup_plan for backup_plan in response["BackupPlansList"] if backup_plan["BackupPlanName"] == backup_plan_name ])
        if "NextToken" not in response:
            break
        kwargs = {"NextToken": response["NextToken"]}
    assert len(backup_plans) <= 1

    if len(backup_plans) == 0:
        spear.log(f"Backup plan '{backup_plan_name}' doesn't exist.")
        backup_plan = None
    else:
        backup_plan = {"BackupPlanId": backup_plans[0]["BackupPlanId"], "BackupPlanName": backup_plan_name}
        response = call_aws_func(func=backup.list_backup_selections, BackupPlanId=backup_plan["BackupPlanId"])
        assert "NextToken" not in response
        selection_names = [ selection["SelectionName"] for selection in response["BackupSelectionsList"] ]
        spear.log(f"Backup plan '{backup_plan_name}' ({backup_plan['BackupPlanId']}) has selections: ", selection_names)
        assert set(selection_names) <= {get_aws_backup_selection_name(args=args)}
        backup_plan["SelectionIds"] = [ selection["SelectionId"] for selection in response["BackupSelectionsList"] ]

    spear.log(f"Finished looking for backup plan '{backup_plan_name}'.")

    return backup_plan

# Returns the volumes named <aws-instance-name>-volume-*, which must be available or attached to one of aws_instances.
def _get_aws_volumes_to_destroy(args, aws_session, aws_instances):
    ec2 = aws_session.client("ec2")
    volume_name_prefix = get_aws_volume_name(args=args, name="")
    spear.log(f"Looking for volumes named '{volume_name_prefix}*'...")

    filters = [{"Name": "tag:Name", "Values": [volume_name_prefix + "*"]}, {"Name": "status", "Values": ["creating", "available", "in-use"]}]
    volumes = call_aws_func(func=ec2.describe_volumes, Filters=filters)["Volumes"]
    spear.log(f"Found {len(volumes)} volumes:")
    if len(volumes) == 0:
        spear.log_no_prefix("    None")
    else:
        log_table(rows=[ {"VolumeId": volume["VolumeId"], "Name": get_aws_tag(resource=volume, key="Name"), "State": volume["State"], "Size": volume["Size"], "InstanceId": ", ".join([ attachment["InstanceId"] for attachment in volume["Attachments"] ])} for volume in volumes ])

    instance_ids = [ aws_instance["InstanceId"] for aws_instance in aws_instances ]
    for volume in volumes:
        assert all([ attachment["InstanceId"] in instance_ids for attachment in volume["Attachments"] ])

    spear.log(f"Finished looking for volumes named '{volume_name_prefix}*'.")

    return volumes

# Returns the snapshots that the update script took (see get_aws_snapshot_description(...)). AWS Backup's snapshots
# have a different description, so they aren't included.
def _get_aws_snapshots_to_destroy(args, aws_session, server_type):
    spear.log(f"Looking for snapshots taken by run_server_{server_type}_update.py...")
    ec2 = aws_session.client("ec2")

    description_pattern = get_aws_snapshot_description(args=args, old_instance_id="*", update_id="*")
    response = call_aws_func(func=ec2.describe_snapshots, OwnerIds=["self"], Filters=[{"Name": "description", "Values": [description_pattern]}])
    snapshots = response["Snapshots"]
    spear.log(f"Found {len(snapshots)} snapshots:")
    if len(snapshots) == 0:
        spear.log_no_prefix("    None")
    else:
        log_table(rows=[ {"SnapshotId": snapshot["SnapshotId"], "VolumeId": snapshot["VolumeId"], "StartTime": snapshot["StartTime"], "Description": snapshot["Description"]} for snapshot in snapshots ])

    # The "*" wildcards in description_pattern match any string, so we check each description more strictly.
    for snapshot in snapshots:
        match = re.fullmatch(r".*\((i-[0-9a-f]+), ([0-9]{8}T[0-9]{6}Z)\)", snapshot["Description"])
        assert match is not None
        assert snapshot["Description"] == get_aws_snapshot_description(args=args, old_instance_id=match.group(1), update_id=match.group(2))

    spear.log(f"Finished looking for snapshots taken by run_server_{server_type}_update.py.")

    return snapshots

# Returns the elastic IP, or None if there isn't one. The elastic IP must not be associated with an instance other than
# one of aws_instances.
def _get_aws_elastic_ip_to_destroy(args, aws_session, aws_instances):
    ec2 = aws_session.client("ec2")
    elastic_ip_name = get_aws_elastic_ip_name(args=args)
    spear.log(f"Looking for elastic IP '{elastic_ip_name}'...")

    response = call_aws_func(func=ec2.describe_addresses, Filters=[{"Name": "tag:Name", "Values": [elastic_ip_name]}])
    assert len(response["Addresses"]) <= 1
    if len(response["Addresses"]) == 0:
        spear.log(f"Elastic IP '{elastic_ip_name}' doesn't exist.")
        elastic_ip = None
    else:
        elastic_ip = response["Addresses"][0]
        spear.log(f"Elastic IP '{elastic_ip_name}': {elastic_ip['PublicIp']} ({elastic_ip['AllocationId']}), associated with: ", elastic_ip.get("InstanceId"))
        assert elastic_ip.get("InstanceId") in [None] + [ aws_instance["InstanceId"] for aws_instance in aws_instances ]
        assert elastic_ip.get("NetworkInterfaceId") is None or elastic_ip.get("InstanceId") is not None

    spear.log(f"Finished looking for elastic IP '{elastic_ip_name}'.")

    return elastic_ip

# Returns the security group that update_aws_security_groups(...) created in the default VPC, or None if there isn't
# one.
def _get_aws_security_group_to_destroy(args, aws_session):
    ec2 = aws_session.client("ec2")
    security_group_name = get_aws_security_group_name(args=args)
    spear.log(f"Looking for security group '{security_group_name}'...")

    vpc_id = get_aws_default_vpc_id(args=args, aws_session=aws_session)
    response = call_aws_func(func=ec2.describe_security_groups, Filters=[{"Name": "vpc-id", "Values": [vpc_id]}, {"Name": "group-name", "Values": [security_group_name]}])
    assert len(response["SecurityGroups"]) <= 1
    if len(response["SecurityGroups"]) == 0:
        spear.log(f"Security group '{security_group_name}' doesn't exist.")
        security_group = None
    else:
        security_group = response["SecurityGroups"][0]
        spear.log(f"Security group '{security_group_name}': ", security_group["GroupId"])

    spear.log(f"Finished looking for security group '{security_group_name}'.")

    return security_group

def _delete_aws_backup_plan(aws_session, backup_plan):
    spear.log(f"Deleting backup plan '{backup_plan['BackupPlanName']}'...")
    backup = aws_session.client("backup")
    for selection_id in backup_plan["SelectionIds"]:
        call_aws_func(func=backup.delete_backup_selection, BackupPlanId=backup_plan["BackupPlanId"], SelectionId=selection_id)
    call_aws_func(func=backup.delete_backup_plan, BackupPlanId=backup_plan["BackupPlanId"])
    spear.log(f"Finished deleting backup plan '{backup_plan['BackupPlanName']}'.")

# Like the update scripts, we rename each instance to <aws-instance-name>-terminated before terminating it, so it is
# easy to follow what is happening in the EC2 console.
def _terminate_aws_instances(args, aws_session, aws_instances):
    spear.log("Terminating instances...")
    ec2 = aws_session.client("ec2")
    terminated_instance_name = get_aws_terminated_instance_name(aws_instance_name=args.aws_instance_name)
    for aws_instance in aws_instances:
        if get_aws_tag(resource=aws_instance, key="Name") != terminated_instance_name:
            spear.log(f"Renaming instance {aws_instance['InstanceId']}: ", terminated_instance_name)
            call_aws_func(func=ec2.create_tags, Resources=[aws_instance["InstanceId"]], Tags=[{"Key": "Name", "Value": terminated_instance_name}])
    instance_ids = [ aws_instance["InstanceId"] for aws_instance in aws_instances ]
    call_aws_func(func=ec2.terminate_instances, InstanceIds=instance_ids)
    wait_for_aws(aws_session=aws_session, waiter_name="instance_terminated", InstanceIds=instance_ids)
    spear.log("Finished terminating instances.")

# We look for the volumes again, because terminating the instances deletes the volumes that they were launched with,
# and detaches the data volumes. Every remaining volume must be available.
def _delete_aws_volumes(args, aws_session):
    spear.log("Deleting volumes...")
    ec2 = aws_session.client("ec2")

    volumes = _get_aws_volumes_to_destroy(args=args, aws_session=aws_session, aws_instances=[])
    for volume in volumes:
        assert volume["State"] == "available"
        spear.log(f"Deleting volume: {volume['VolumeId']} ({get_aws_tag(resource=volume, key='Name')})")
        call_aws_func(func=ec2.delete_volume, VolumeId=volume["VolumeId"])

    spear.log("Finished deleting volumes.")

def _delete_aws_snapshots(aws_session, snapshots):
    spear.log("Deleting snapshots...")
    ec2 = aws_session.client("ec2")
    for snapshot in snapshots:
        spear.log("Deleting snapshot: ", snapshot["SnapshotId"])
        call_aws_func(func=ec2.delete_snapshot, SnapshotId=snapshot["SnapshotId"])
    spear.log("Finished deleting snapshots.")

# Terminating the instance disassociates the elastic IP.
def _release_aws_elastic_ip(aws_session, elastic_ip):
    spear.log(f"Releasing elastic IP {elastic_ip['PublicIp']}...")
    ec2 = aws_session.client("ec2")
    call_aws_func(func=ec2.release_address, AllocationId=elastic_ip["AllocationId"])
    spear.log(f"Finished releasing elastic IP {elastic_ip['PublicIp']}.")

# EC2 might not have released the terminated instances' network interfaces yet, in which case deleting the security
# group fails. If this happens, run the destroy script again.
def _delete_aws_security_group(aws_session, security_group):
    spear.log(f"Deleting security group '{security_group['GroupName']}'...")
    ec2 = aws_session.client("ec2")
    call_aws_func(func=ec2.delete_security_group, GroupId=security_group["GroupId"])
    spear.log(f"Finished deleting security group '{security_group['GroupName']}'.")


#
# Private common
#

def _get_cmd_lines(cmd_args):
    cmd_lines = []
    for key, value in cmd_args.items():
        if isinstance(value, list):
            assert len(value) > 0
            values = value
        else:
            values = [value]
        for item in values:
            if item is None or item == "":
                cmd_lines.append([key])
            else:
                cmd_lines.append([key, str(item)])
    return cmd_lines

def _get_data_mount_points(saved):
    filesystem_devices = get_filesystem_devices(lsblk_str=saved["lsblk"], volume_ids=saved["data_volume_ids"])
    return [ mount_point for volume_id in saved["data_volume_ids"] for mount_point in filesystem_devices[volume_id]["mountpoints"] if mount_point is not None ]

# The server's port setting (e.g., "ssl:5432") is relative to the server, so we replace its host (if any) with host.
def _get_p4_port(p4d_server, host):
    protocols = ["tcp", "tcp4", "tcp6", "tcp46", "tcp64", "ssl", "ssl4", "ssl6", "ssl46", "ssl64"]
    tokens = p4d_server["port"].split(":")
    if len(tokens) > 1 and tokens[0] in protocols:
        protocol = tokens[0]
        tokens = tokens[1:]
    else:
        protocol = None
    assert len(tokens) in [1, 2] # [port] or [host, port]
    port = tokens[-1]
    assert port.isdigit()

    if protocol is None:
        return f"{host}:{port}"
    else:
        return f"{protocol}:{host}:{port}"

def _log_volume_summary(volumes, remote_volumes):
    for title, volume_ids in [("EBS volumes that will be moved to the new instance:", volumes["data_volume_ids"]), ("EBS volumes that will NOT be moved to the new instance:", volumes["other_volume_ids"])]:
        spear.log(title)
        log_volume_table(
            volumes=[ volume for volume in volumes["volumes"] if volume["VolumeId"] in volume_ids ],
            block_device_mappings=volumes["block_device_mappings"],
            block_devices_by_serial=remote_volumes["block_devices_by_serial"],
            reasons=volumes["not_moved_reasons"])
